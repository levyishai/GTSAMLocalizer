#include "frcgtsamlocalizer/Localizer.h"
#include "frcgtsamlocalizer/MapFile.h"
#include "frcgtsamlocalizer/Version.h"
#include "frcgtsamlocalizer/WireFormat.h"

#include <jni.h>

#include <cstdint>
#include <exception>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

/*
 * The JNI glue: it only converts between Java byte arrays and the core, with no logic of its own. Every function catches every C++
 * exception, so none reaches the JVM: a failure gives 0, an empty array, or a FAULT result. Only the Java side's solver thread calls these
 * functions with a handle, so a handle is never used from two threads or after it was destroyed. Strings cross as UTF-8 byte arrays,
 * because JNI's own strings need modified UTF-8.
 */
namespace {
    using namespace frcgtsamlocalizer;

    struct NativeLocalizer {
        std::unique_ptr<Localizer> localizer;
        /** The map the localizer started from, which the calibration export compares with. */
        MapState startMap;
        double fieldLengthMeters = 0;
        double fieldWidthMeters = 0;
        std::vector<std::string> warnings;
        /** Set by the fault injection for tests: the next process call throws inside the native code. */
        bool shouldFailNextProcess = false;
    };

    NativeLocalizer *getNativeLocalizer(jlong handle) {
        return reinterpret_cast<NativeLocalizer *>(static_cast<intptr_t>(handle));
    }

    std::vector<uint8_t> toBytes(JNIEnv *environment, jbyteArray array) {
        if (array == nullptr)
            return {};
        const jsize size = environment->GetArrayLength(array);
        std::vector<uint8_t> bytes(static_cast<size_t>(size));
        if (size > 0)
            environment->GetByteArrayRegion(array, 0, size, reinterpret_cast<jbyte *>(bytes.data()));
        return bytes;
    }

    jbyteArray toJavaBytes(JNIEnv *environment, const uint8_t *data, size_t size) {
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
JNIEXPORT jstring JNICALL Java_com_levyishai_frcgtsamlocalizer_jni_FRCGtsamLocalizerJNI_getVersion(JNIEnv *environment, jclass) {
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
JNIEXPORT jlong JNICALL Java_com_levyishai_frcgtsamlocalizer_jni_FRCGtsamLocalizerJNI_create(JNIEnv *environment, jclass, jbyteArray configMessage,
                                                                                           jbyteArray mapMessage) {
    try {
        const std::vector<uint8_t> configBytes = toBytes(environment, configMessage);
        std::string errorMessage;
        const std::optional<LocalizerConfig> config = WireFormat::decodeConfig(configBytes.data(), configBytes.size(), errorMessage);
        if (!config.has_value())
            return 0;

        auto nativeLocalizer = std::make_unique<NativeLocalizer>();
        const std::optional<MapState> map = readMap(toBytes(environment, mapMessage), nativeLocalizer->warnings);
        nativeLocalizer->localizer = std::make_unique<Localizer>(config.value(), map);
        nativeLocalizer->startMap = nativeLocalizer->localizer->exportMap();
        nativeLocalizer->fieldLengthMeters = config->fieldLengthMeters;
        nativeLocalizer->fieldWidthMeters = config->fieldWidthMeters;
        for (const std::string &warning : nativeLocalizer->localizer->getConfigWarnings())
            nativeLocalizer->warnings.push_back(warning);
        return static_cast<jlong>(reinterpret_cast<intptr_t>(nativeLocalizer.release()));
    } catch (...) {
        return 0;
    }
}

JNIEXPORT jbyteArray JNICALL Java_com_levyishai_frcgtsamlocalizer_jni_FRCGtsamLocalizerJNI_process(JNIEnv *environment, jclass, jlong handle,
                                                                                                 jbyteArray batchMessage) {
    std::vector<uint8_t> resultBytes;
    try {
        NativeLocalizer *nativeLocalizer = getNativeLocalizer(handle);
        if (nativeLocalizer == nullptr) {
            resultBytes = createFaultResult(0, "The localizer does not exist");
        } else {
            const std::vector<uint8_t> batchBytes = toBytes(environment, batchMessage);
            std::string errorMessage;
            const std::optional<CycleBatch> batch = WireFormat::decodeBatch(batchBytes.data(), batchBytes.size(), errorMessage);
            if (!batch.has_value()) {
                resultBytes = createFaultResult(0, "The batch could not be read: " + errorMessage);
            } else {
                try {
                    if (nativeLocalizer->shouldFailNextProcess) {
                        nativeLocalizer->shouldFailNextProcess = false;
                        throw std::runtime_error("An injected fault");
                    }
                    resultBytes = WireFormat::encodeResult(nativeLocalizer->localizer->process(batch.value()));
                } catch (const std::exception &exception) {
                    resultBytes = createFaultResult(batch->cycleID, std::string("The native code failed: ") + exception.what());
                }
            }
        }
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
JNIEXPORT jbyteArray JNICALL Java_com_levyishai_frcgtsamlocalizer_jni_FRCGtsamLocalizerJNI_exportMap(JNIEnv *environment, jclass, jlong handle) {
    try {
        NativeLocalizer *nativeLocalizer = getNativeLocalizer(handle);
        if (nativeLocalizer == nullptr || nativeLocalizer->localizer->isFaulted())
            return toJavaBytes(environment, std::string());
        return toJavaBytes(environment, MapFile::serialize(nativeLocalizer->localizer->exportMap()));
    } catch (...) {
        return nullptr;
    }
}

JNIEXPORT jbyteArray JNICALL Java_com_levyishai_frcgtsamlocalizer_jni_FRCGtsamLocalizerJNI_exportLayoutJson(JNIEnv *environment, jclass, jlong handle) {
    try {
        NativeLocalizer *nativeLocalizer = getNativeLocalizer(handle);
        if (nativeLocalizer == nullptr || nativeLocalizer->localizer->isFaulted())
            return toJavaBytes(environment, std::string());
        return toJavaBytes(environment, MapFile::exportLayoutJson(nativeLocalizer->localizer->exportMap(), nativeLocalizer->fieldLengthMeters,
                                                                  nativeLocalizer->fieldWidthMeters));
    } catch (...) {
        return nullptr;
    }
}

JNIEXPORT jbyteArray JNICALL Java_com_levyishai_frcgtsamlocalizer_jni_FRCGtsamLocalizerJNI_exportCalibrationJson(JNIEnv *environment, jclass,
                                                                                                               jlong handle) {
    try {
        NativeLocalizer *nativeLocalizer = getNativeLocalizer(handle);
        if (nativeLocalizer == nullptr || nativeLocalizer->localizer->isFaulted())
            return toJavaBytes(environment, std::string());
        return toJavaBytes(environment, MapFile::exportCalibrationJson(nativeLocalizer->localizer->exportMap(), nativeLocalizer->startMap));
    } catch (...) {
        return nullptr;
    }
}

/**
 * @return a result message that holds only the estimation report now, whatever the report interval
 */
JNIEXPORT jbyteArray JNICALL Java_com_levyishai_frcgtsamlocalizer_jni_FRCGtsamLocalizerJNI_createEstimationReport(JNIEnv *environment, jclass,
                                                                                                                jlong handle) {
    try {
        NativeLocalizer *nativeLocalizer = getNativeLocalizer(handle);
        CycleResult result;
        if (nativeLocalizer != nullptr)
            result.estimationReport = nativeLocalizer->localizer->createEstimationReport();
        return toJavaBytes(environment, WireFormat::encodeResult(result));
    } catch (...) {
        return nullptr;
    }
}

/**
 * @return the warnings about the config and the map, one per line
 */
JNIEXPORT jbyteArray JNICALL Java_com_levyishai_frcgtsamlocalizer_jni_FRCGtsamLocalizerJNI_getWarnings(JNIEnv *environment, jclass, jlong handle) {
    try {
        NativeLocalizer *nativeLocalizer = getNativeLocalizer(handle);
        std::string text;
        if (nativeLocalizer != nullptr) {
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
JNIEXPORT void JNICALL Java_com_levyishai_frcgtsamlocalizer_jni_FRCGtsamLocalizerJNI_injectNativeFault(JNIEnv *, jclass, jlong handle) {
    NativeLocalizer *nativeLocalizer = getNativeLocalizer(handle);
    if (nativeLocalizer != nullptr)
        nativeLocalizer->shouldFailNextProcess = true;
}

JNIEXPORT void JNICALL Java_com_levyishai_frcgtsamlocalizer_jni_FRCGtsamLocalizerJNI_destroy(JNIEnv *, jclass, jlong handle) {
    try {
        delete getNativeLocalizer(handle);
    } catch (...) {
    }
}
}
