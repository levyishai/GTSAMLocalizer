#include "gtsamlocalizer/Localizer.h"
#include "gtsamlocalizer/MapFile.h"
#include "gtsamlocalizer/Version.h"
#include "gtsamlocalizer/WireFormat.h"

#include <jni.h>

#include <cstdint>
#include <exception>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

/*
 * The JNI glue: it only converts between Java byte arrays and the core, with no logic of its own. Every function catches every C++
 * exception, so none reaches the JVM: a failure gives 0, an empty array, or a FAULT result. Handles are opaque IDs backed by a synchronized
 * registry of shared pointers, so invalid, stale, or concurrently destroyed handles cannot cause use-after-free or double-free. Strings
 * cross as UTF-8 byte arrays, because JNI's own strings need modified UTF-8.
 */
namespace {
    using namespace gtsamlocalizer;

    struct NativeLocalizer {
        std::mutex mutex;
        std::unique_ptr<Localizer> localizer;
        /** The map the localizer started from, which the calibration export compares with. */
        MapState startMap;
        double fieldLengthMeters = 0;
        double fieldWidthMeters = 0;
        std::vector<std::string> warnings;
        /** Set by the fault injection for tests: the next process call throws inside the native code. */
        bool shouldFailNextProcess = false;
        /** Latched when a process call throws in the native code: an exception that escaped Localizer::process(), or the injected fault. */
        bool isNativeFaulted = false;
        std::string nativeFaultMessage;
    };

    /** The localizers by their handles. Everything but the mutex is read and written only while the mutex is held. */
    struct Registry {
        std::mutex mutex;
        std::map<jlong, std::shared_ptr<NativeLocalizer>> localizers;
        jlong nextHandle = 1;
    };

    // The registry is never destroyed: at exit, static destructors would run while a solver thread may still be inside process(), and its
    // next lookup would read a destroyed map. The process ends anyway, so nothing is lost by leaving it.
    Registry &getRegistry() {
        static Registry *const registry = new Registry();
        return *registry;
    }

    jlong registerNativeLocalizer(std::shared_ptr<NativeLocalizer> localizer) {
        Registry &registry = getRegistry();
        std::lock_guard<std::mutex> lock(registry.mutex);
        const jlong handle = registry.nextHandle++;
        registry.localizers.emplace(handle, std::move(localizer));
        return handle;
    }

    std::shared_ptr<NativeLocalizer> acquireNativeLocalizer(jlong handle) {
        if (handle <= 0)
            return nullptr;
        Registry &registry = getRegistry();
        std::lock_guard<std::mutex> lock(registry.mutex);
        const auto entry = registry.localizers.find(handle);
        return entry == registry.localizers.end() ? nullptr : entry->second;
    }

    void unregisterNativeLocalizer(jlong handle) {
        if (handle <= 0)
            return;
        // Declared before the lock, so the localizer is destroyed after the lock is released: GTSAM's teardown does not hold the registry.
        std::shared_ptr<NativeLocalizer> removed;
        Registry &registry = getRegistry();
        std::lock_guard<std::mutex> lock(registry.mutex);
        const auto entry = registry.localizers.find(handle);
        if (entry != registry.localizers.end()) {
            removed = std::move(entry->second);
            registry.localizers.erase(entry);
        }
    }

    bool isFaulted(const NativeLocalizer &nativeLocalizer) {
        return nativeLocalizer.isNativeFaulted || nativeLocalizer.localizer->isFaulted();
    }

    std::vector<uint8_t> toBytes(JNIEnv *environment, jbyteArray array) {
        if (array == nullptr)
            return {};
        const jsize size = environment->GetArrayLength(array);
        if (size <= 0)
            return {};
        std::vector<uint8_t> bytes(static_cast<size_t>(size));
        environment->GetByteArrayRegion(array, 0, size, reinterpret_cast<jbyte *>(bytes.data()));
        return bytes;
    }

    jbyteArray toJavaBytes(JNIEnv *environment, const uint8_t *data, size_t size) {
        if (size > static_cast<size_t>(std::numeric_limits<jsize>::max()))
            return nullptr;
        const jbyteArray array = environment->NewByteArray(static_cast<jsize>(size));
        if (array != nullptr && size > 0)
            environment->SetByteArrayRegion(array, 0, static_cast<jsize>(size), reinterpret_cast<const jbyte *>(data));
        return array;
    }

    jbyteArray toJavaBytes(JNIEnv *environment, const std::vector<uint8_t> &bytes) {
        return toJavaBytes(environment, bytes.data(), bytes.size());
    }

    jbyteArray toJavaBytes(JNIEnv *environment, const std::string &text) {
        return toJavaBytes(environment, reinterpret_cast<const uint8_t *>(text.data()), text.size());
    }

    std::vector<uint8_t> createFaultResult(int64_t cycleID, const std::string &message) {
        CycleResult result;
        result.cycleID = cycleID;
        result.isFaulted = true;
        result.faultMessage = message;
        return WireFormat::encodeResult(result);
    }

    std::vector<uint8_t> latchNativeFault(NativeLocalizer &nativeLocalizer, int64_t cycleID, const std::string &message) {
        nativeLocalizer.isNativeFaulted = true;
        nativeLocalizer.nativeFaultMessage = message;
        return createFaultResult(cycleID, message);
    }

    /**
     * @return the result message of the batch. A failure inside the native code latches a fault, which every later call returns.
     */
    std::vector<uint8_t> processBatch(NativeLocalizer &nativeLocalizer, const CycleBatch &batch) {
        std::lock_guard<std::mutex> lock(nativeLocalizer.mutex);
        if (nativeLocalizer.isNativeFaulted)
            return createFaultResult(batch.cycleID, nativeLocalizer.nativeFaultMessage);
        try {
            if (nativeLocalizer.shouldFailNextProcess) {
                nativeLocalizer.shouldFailNextProcess = false;
                throw std::runtime_error("An injected fault");
            }
            return WireFormat::encodeResult(nativeLocalizer.localizer->process(batch));
        } catch (const std::exception &exception) {
            return latchNativeFault(nativeLocalizer, batch.cycleID, std::string("The native code failed: ") + exception.what());
        } catch (...) {
            return latchNativeFault(nativeLocalizer, batch.cycleID, "The native code failed");
        }
    }

    /**
     * @return the result message of the batch message, which is a FAULT result when the localizer does not exist or the batch cannot be read
     */
    std::vector<uint8_t> processBatchMessage(jlong handle, const std::vector<uint8_t> &batchBytes) {
        const std::shared_ptr<NativeLocalizer> nativeLocalizer = acquireNativeLocalizer(handle);
        if (nativeLocalizer == nullptr)
            return createFaultResult(0, "The localizer does not exist");
        std::string errorMessage;
        const std::optional<CycleBatch> batch = WireFormat::decodeBatch(batchBytes.data(), batchBytes.size(), errorMessage);
        if (!batch.has_value())
            return createFaultResult(0, "The batch could not be read: " + errorMessage);
        return processBatch(*nativeLocalizer, batch.value());
    }

    /**
     * @return the saved map to start from, or nothing for no map, or when the map cannot be read, which adds a warning: a missing or corrupt
     * map falls back to the layout in the config
     */
    std::optional<MapState> readMap(const std::vector<uint8_t> &mapMessage, std::vector<std::string> &warnings) {
        if (mapMessage.empty())
            return std::nullopt;
        std::string errorMessage;
        const std::optional<std::string> mapText = WireFormat::decodeMap(mapMessage.data(), mapMessage.size(), errorMessage);
        if (!mapText.has_value()) {
            warnings.push_back("The map message could not be read (" + errorMessage + "), so the config's layout is used");
            return std::nullopt;
        }
        if (mapText->empty())
            return std::nullopt;
        std::optional<MapState> map = MapFile::parse(mapText.value(), errorMessage);
        if (!map.has_value())
            warnings.push_back("The map could not be read (" + errorMessage + "), so the config's layout is used");
        return map;
    }
}

extern "C" {
JNIEXPORT jstring JNICALL Java_com_levyishai_gtsamlocalizer_jni_GTSAMLocalizerJNI_getVersion(JNIEnv *environment, jclass) {
    try {
        return environment->NewStringUTF(LIBRARY_VERSION);
    } catch (...) {
        return nullptr;
    }
}

/**
 * @return the handle of a new localizer, or 0 if the config message cannot be read. An invalid config gives a localizer in FAULT, whose
 * results say why. A map that cannot be read gives a warning, and the config's layout.
 */
JNIEXPORT jlong JNICALL Java_com_levyishai_gtsamlocalizer_jni_GTSAMLocalizerJNI_create(JNIEnv *environment, jclass, jbyteArray configMessage,
                                                                                           jbyteArray mapMessage) {
    try {
        const std::vector<uint8_t> configBytes = toBytes(environment, configMessage);
        std::string errorMessage;
        const std::optional<LocalizerConfig> config = WireFormat::decodeConfig(configBytes.data(), configBytes.size(), errorMessage);
        if (!config.has_value())
            return 0;

        auto nativeLocalizer = std::make_shared<NativeLocalizer>();
        const std::optional<MapState> map = readMap(toBytes(environment, mapMessage), nativeLocalizer->warnings);
        nativeLocalizer->localizer = std::make_unique<Localizer>(config.value(), map);
        nativeLocalizer->startMap = nativeLocalizer->localizer->exportMap();
        nativeLocalizer->fieldLengthMeters = config->fieldLengthMeters;
        nativeLocalizer->fieldWidthMeters = config->fieldWidthMeters;
        for (const std::string &warning : nativeLocalizer->localizer->getConfigWarnings())
            nativeLocalizer->warnings.push_back(warning);
        return registerNativeLocalizer(std::move(nativeLocalizer));
    } catch (...) {
        return 0;
    }
}

JNIEXPORT jbyteArray JNICALL Java_com_levyishai_gtsamlocalizer_jni_GTSAMLocalizerJNI_process(JNIEnv *environment, jclass, jlong handle,
                                                                                                 jbyteArray batchMessage) {
    std::vector<uint8_t> resultBytes;
    try {
        resultBytes = processBatchMessage(handle, toBytes(environment, batchMessage));
    } catch (...) {
        try {
            resultBytes = createFaultResult(0, "The native code failed");
        } catch (...) {
            return nullptr;
        }
    }
    try {
        return toJavaBytes(environment, resultBytes);
    } catch (...) {
        return nullptr;
    }
}

/**
 * @return the map's text, as MapFile writes it, or an empty array when the localizer is faulted
 */
JNIEXPORT jbyteArray JNICALL Java_com_levyishai_gtsamlocalizer_jni_GTSAMLocalizerJNI_exportMap(JNIEnv *environment, jclass, jlong handle) {
    try {
        const std::shared_ptr<NativeLocalizer> nativeLocalizer = acquireNativeLocalizer(handle);
        if (nativeLocalizer == nullptr)
            return toJavaBytes(environment, std::string());
        std::lock_guard<std::mutex> lock(nativeLocalizer->mutex);
        if (isFaulted(*nativeLocalizer))
            return toJavaBytes(environment, std::string());
        return toJavaBytes(environment, MapFile::serialize(nativeLocalizer->localizer->exportMap()));
    } catch (...) {
        return nullptr;
    }
}

JNIEXPORT jbyteArray JNICALL Java_com_levyishai_gtsamlocalizer_jni_GTSAMLocalizerJNI_exportLayoutJson(JNIEnv *environment, jclass, jlong handle) {
    try {
        const std::shared_ptr<NativeLocalizer> nativeLocalizer = acquireNativeLocalizer(handle);
        if (nativeLocalizer == nullptr)
            return toJavaBytes(environment, std::string());
        std::lock_guard<std::mutex> lock(nativeLocalizer->mutex);
        if (isFaulted(*nativeLocalizer))
            return toJavaBytes(environment, std::string());
        return toJavaBytes(environment, MapFile::exportLayoutJson(nativeLocalizer->localizer->exportMap(), nativeLocalizer->fieldLengthMeters,
                                                                  nativeLocalizer->fieldWidthMeters));
    } catch (...) {
        return nullptr;
    }
}

JNIEXPORT jbyteArray JNICALL Java_com_levyishai_gtsamlocalizer_jni_GTSAMLocalizerJNI_exportCalibrationJson(JNIEnv *environment, jclass,
                                                                                                               jlong handle) {
    try {
        const std::shared_ptr<NativeLocalizer> nativeLocalizer = acquireNativeLocalizer(handle);
        if (nativeLocalizer == nullptr)
            return toJavaBytes(environment, std::string());
        std::lock_guard<std::mutex> lock(nativeLocalizer->mutex);
        if (isFaulted(*nativeLocalizer))
            return toJavaBytes(environment, std::string());
        return toJavaBytes(environment, MapFile::exportCalibrationJson(nativeLocalizer->localizer->exportMap(), nativeLocalizer->startMap));
    } catch (...) {
        return nullptr;
    }
}

/**
 * @return a result message that holds only the estimation report now, whatever the report interval
 */
JNIEXPORT jbyteArray JNICALL Java_com_levyishai_gtsamlocalizer_jni_GTSAMLocalizerJNI_createEstimationReport(JNIEnv *environment, jclass,
                                                                                                                jlong handle) {
    try {
        const std::shared_ptr<NativeLocalizer> nativeLocalizer = acquireNativeLocalizer(handle);
        CycleResult result;
        if (nativeLocalizer != nullptr) {
            std::lock_guard<std::mutex> lock(nativeLocalizer->mutex);
            if (!isFaulted(*nativeLocalizer))
                result.estimationReport = nativeLocalizer->localizer->createEstimationReport();
        }
        return toJavaBytes(environment, WireFormat::encodeResult(result));
    } catch (...) {
        return nullptr;
    }
}

/**
 * @return the warnings about the config and the map, one per line
 */
JNIEXPORT jbyteArray JNICALL Java_com_levyishai_gtsamlocalizer_jni_GTSAMLocalizerJNI_getWarnings(JNIEnv *environment, jclass, jlong handle) {
    try {
        const std::shared_ptr<NativeLocalizer> nativeLocalizer = acquireNativeLocalizer(handle);
        std::string text;
        if (nativeLocalizer != nullptr) {
            std::lock_guard<std::mutex> lock(nativeLocalizer->mutex);
            for (const std::string &warning : nativeLocalizer->warnings)
                text += (text.empty() ? "" : "\n") + warning;
        }
        return toJavaBytes(environment, text);
    } catch (...) {
        return nullptr;
    }
}

/**
 * For tests: makes the next process call throw inside the native code, to check that a native failure becomes a FAULT.
 */
JNIEXPORT void JNICALL Java_com_levyishai_gtsamlocalizer_jni_GTSAMLocalizerJNI_injectNativeFault(JNIEnv *, jclass, jlong handle) {
    try {
        const std::shared_ptr<NativeLocalizer> nativeLocalizer = acquireNativeLocalizer(handle);
        if (nativeLocalizer != nullptr) {
            std::lock_guard<std::mutex> lock(nativeLocalizer->mutex);
            nativeLocalizer->shouldFailNextProcess = true;
        }
    } catch (...) {
    }
}

JNIEXPORT void JNICALL Java_com_levyishai_gtsamlocalizer_jni_GTSAMLocalizerJNI_destroy(JNIEnv *, jclass, jlong handle) {
    try {
        unregisterNativeLocalizer(handle);
    } catch (...) {
    }
}
}
