#include "gtsamlocalizer/MessageLocalizer.h"
#include "gtsamlocalizer/SwerveOdometryStepBuilder.h"
#include "gtsamlocalizer/SwerveStepArrays.h"
#include "gtsamlocalizer/Version.h"
#include "gtsamlocalizer/WireFormat.h"

#include <jni.h>

#include <array>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

/*
 * The JNI glue: it only converts between Java arrays and the core (MessageLocalizer's messages as byte arrays, the swerve step builder's
 * samples and step fits as arrays of numbers), with no logic of its own. Every function catches every C++ exception, so none reaches the
 * JVM: a failure gives 0, null, an empty array, or a FAULT result. Handles are opaque IDs backed by a synchronized registry of shared
 * pointers, so invalid, stale, or concurrently destroyed handles cannot cause use-after-free or double-free. Strings cross as UTF-8 byte
 * arrays, because JNI's own strings need modified UTF-8.
 */
namespace {
    using namespace gtsamlocalizer;

    /** A localizer and the lock that serializes the calls on it, which may come from more than one Java thread. */
    struct NativeLocalizer {
        std::mutex mutex;
        std::unique_ptr<MessageLocalizer> localizer;
    };

    /**
     * A swerve step builder with the lock that serializes the calls on it, and the buffers a call reads its samples into and writes its
     * fits from, kept between calls so that a robot loop's call allocates as little as it can.
     */
    struct NativeSwerveStepBuilder {
        NativeSwerveStepBuilder(const std::vector<SwerveModuleLocation> &moduleLocations, const OdometryStepConfig &config,
                                const std::vector<double> &forwardKinematics) : builder(moduleLocations, config, forwardKinematics) {
        }

        std::mutex mutex;
        SwerveOdometryStepBuilder builder;
        std::vector<double> sampleValues;
        std::vector<SwerveOdometrySample> samples;
        std::vector<SwerveStepFit> fits;
        std::vector<double> fitValues;
    };

    /**
     * The native objects of one kind by their handles. Everything but the mutex is read and written only while the mutex is held.
     */
    template<typename NativeObject>
    struct Registry {
        std::mutex mutex;
        std::map<jlong, std::shared_ptr<NativeObject>> objects;
        jlong nextHandle = 1;
    };

    // A registry is never destroyed: at exit, static destructors would run while a solver thread may still be inside process(), and its
    // next lookup would read a destroyed map. The process ends anyway, so nothing is lost by leaving it.
    template<typename NativeObject>
    Registry<NativeObject> &getRegistry() {
        static Registry<NativeObject> *const registry = new Registry<NativeObject>();
        return *registry;
    }

    template<typename NativeObject>
    jlong registerNativeObject(std::shared_ptr<NativeObject> object) {
        Registry<NativeObject> &registry = getRegistry<NativeObject>();
        std::lock_guard<std::mutex> lock(registry.mutex);
        const jlong handle = registry.nextHandle++;
        registry.objects.emplace(handle, std::move(object));
        return handle;
    }

    template<typename NativeObject>
    std::shared_ptr<NativeObject> acquireNativeObject(jlong handle) {
        if (handle <= 0)
            return nullptr;
        Registry<NativeObject> &registry = getRegistry<NativeObject>();
        std::lock_guard<std::mutex> lock(registry.mutex);
        const auto entry = registry.objects.find(handle);
        return entry == registry.objects.end() ? nullptr : entry->second;
    }

    template<typename NativeObject>
    void unregisterNativeObject(jlong handle) {
        if (handle <= 0)
            return;
        // Declared before the lock, so the object is destroyed after the lock is released: GTSAM's teardown does not hold the registry.
        std::shared_ptr<NativeObject> removed;
        Registry<NativeObject> &registry = getRegistry<NativeObject>();
        std::lock_guard<std::mutex> lock(registry.mutex);
        const auto entry = registry.objects.find(handle);
        if (entry != registry.objects.end()) {
            removed = std::move(entry->second);
            registry.objects.erase(entry);
        }
    }

    jlong registerNativeLocalizer(std::shared_ptr<NativeLocalizer> localizer) {
        return registerNativeObject(std::move(localizer));
    }

    std::shared_ptr<NativeLocalizer> acquireNativeLocalizer(jlong handle) {
        return acquireNativeObject<NativeLocalizer>(handle);
    }

    void unregisterNativeLocalizer(jlong handle) {
        unregisterNativeObject<NativeLocalizer>(handle);
    }

    /** @return the array's numbers, or none for a missing or empty array */
    std::vector<double> toNumbers(JNIEnv *environment, jdoubleArray array) {
        if (array == nullptr)
            return {};
        const jsize size = environment->GetArrayLength(array);
        if (size <= 0)
            return {};
        std::vector<double> numbers(static_cast<size_t>(size));
        environment->GetDoubleArrayRegion(array, 0, size, numbers.data());
        return numbers;
    }

    /**
     * @param config set to the config whose values the array holds, in the order of OdometryStepConfig's fields
     * @return whether the array holds one value per field
     */
    bool readStepConfig(JNIEnv *environment, jdoubleArray configValues, OdometryStepConfig &config) {
        std::array<double, OdometryStepConfig::FIELD_COUNT> values{};
        if (configValues == nullptr || environment->GetArrayLength(configValues) != static_cast<jsize>(values.size()))
            return false;
        environment->GetDoubleArrayRegion(configValues, 0, static_cast<jsize>(values.size()), values.data());
        config = OdometryStepConfig::fromValues(values);
        return true;
    }

    /** @return the module locations of an array of x and y pairs, or none if the array does not hold pairs */
    std::vector<SwerveModuleLocation> toModuleLocations(const std::vector<double> &coordinates) {
        std::vector<SwerveModuleLocation> moduleLocations;
        if (coordinates.size() % 2 != 0)
            return moduleLocations;
        for (size_t i = 0; i < coordinates.size(); i += 2)
            moduleLocations.push_back({coordinates[i], coordinates[i + 1]});
        return moduleLocations;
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

    /**
     * Calls a function on the handle's localizer under its lock.
     *
     * @param createMissingAnswer makes the answer for a handle that has no localizer; called only then
     * @return the function's answer as a Java array, the missing answer when the handle has no localizer, or null if anything fails
     */
    template<typename CreateMissingAnswer, typename Function>
    jbyteArray callLocalizer(JNIEnv *environment, jlong handle, CreateMissingAnswer createMissingAnswer, Function function) {
        try {
            const std::shared_ptr<NativeLocalizer> nativeLocalizer = acquireNativeLocalizer(handle);
            if (nativeLocalizer == nullptr)
                return toJavaBytes(environment, createMissingAnswer());
            std::lock_guard<std::mutex> lock(nativeLocalizer->mutex);
            return toJavaBytes(environment, function(*nativeLocalizer->localizer));
        } catch (...) {
            return nullptr;
        }
    }

    /** The answer of a text export for a handle that has no localizer. */
    std::string createEmptyText() {
        return {};
    }

    std::vector<uint8_t> createMissingLocalizerResult() {
        CycleResult result;
        result.isFaulted = true;
        result.faultMessage = "The localizer does not exist";
        return WireFormat::encodeResult(result);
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
        // Java learns only that the config could not be read, by the 0, so the reason is not passed on.
        std::string errorMessage;
        std::unique_ptr<MessageLocalizer> localizer = MessageLocalizer::create(toBytes(environment, configMessage), toBytes(environment, mapMessage),
                                                                               errorMessage);
        if (localizer == nullptr)
            return 0;
        auto nativeLocalizer = std::make_shared<NativeLocalizer>();
        nativeLocalizer->localizer = std::move(localizer);
        return registerNativeLocalizer(std::move(nativeLocalizer));
    } catch (...) {
        return 0;
    }
}

JNIEXPORT jbyteArray JNICALL Java_com_levyishai_gtsamlocalizer_jni_GTSAMLocalizerJNI_process(JNIEnv *environment, jclass, jlong handle,
                                                                                                 jbyteArray batchMessage) {
    try {
        const std::vector<uint8_t> batchBytes = toBytes(environment, batchMessage);
        return callLocalizer(environment, handle, createMissingLocalizerResult,
                             [&](MessageLocalizer &localizer) { return localizer.process(batchBytes); });
    } catch (...) {
        return nullptr;
    }
}

/**
 * @return the map's text, as MapFile writes it, or an empty array when the localizer is faulted
 */
JNIEXPORT jbyteArray JNICALL Java_com_levyishai_gtsamlocalizer_jni_GTSAMLocalizerJNI_exportMap(JNIEnv *environment, jclass, jlong handle) {
    return callLocalizer(environment, handle, createEmptyText, [](MessageLocalizer &localizer) { return localizer.exportMap(); });
}

JNIEXPORT jbyteArray JNICALL Java_com_levyishai_gtsamlocalizer_jni_GTSAMLocalizerJNI_exportLayoutJson(JNIEnv *environment, jclass, jlong handle) {
    return callLocalizer(environment, handle, createEmptyText, [](MessageLocalizer &localizer) { return localizer.exportLayoutJson(); });
}

JNIEXPORT jbyteArray JNICALL Java_com_levyishai_gtsamlocalizer_jni_GTSAMLocalizerJNI_exportCalibrationJson(JNIEnv *environment, jclass,
                                                                                                               jlong handle) {
    return callLocalizer(environment, handle, createEmptyText, [](MessageLocalizer &localizer) { return localizer.exportCalibrationJson(); });
}

/**
 * @return a result message that holds only the estimation report now, whatever the report interval
 */
JNIEXPORT jbyteArray JNICALL Java_com_levyishai_gtsamlocalizer_jni_GTSAMLocalizerJNI_createEstimationReport(JNIEnv *environment, jclass,
                                                                                                                jlong handle) {
    return callLocalizer(environment, handle, [] { return WireFormat::encodeResult(CycleResult()); },
                         [](MessageLocalizer &localizer) { return localizer.createEstimationReport(); });
}

/**
 * @return the warnings about the config and the map, one per line
 */
JNIEXPORT jbyteArray JNICALL Java_com_levyishai_gtsamlocalizer_jni_GTSAMLocalizerJNI_getWarnings(JNIEnv *environment, jclass, jlong handle) {
    return callLocalizer(environment, handle, createEmptyText, [](MessageLocalizer &localizer) { return localizer.getWarnings(); });
}

/**
 * For tests: makes the next process call throw inside the native code, to check that a native failure becomes a FAULT.
 */
JNIEXPORT void JNICALL Java_com_levyishai_gtsamlocalizer_jni_GTSAMLocalizerJNI_injectNativeFault(JNIEnv *, jclass, jlong handle) {
    try {
        const std::shared_ptr<NativeLocalizer> nativeLocalizer = acquireNativeLocalizer(handle);
        if (nativeLocalizer != nullptr) {
            std::lock_guard<std::mutex> lock(nativeLocalizer->mutex);
            nativeLocalizer->localizer->injectFault();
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

/**
 * @return the handle of a new swerve step builder, or 0 if the module locations, the fit matrix or the config cannot be used
 */
JNIEXPORT jlong JNICALL Java_com_levyishai_gtsamlocalizer_jni_GTSAMLocalizerJNI_createSwerveStepBuilder(
        JNIEnv *environment, jclass, jdoubleArray moduleLocations, jdoubleArray forwardKinematics, jdoubleArray configValues) {
    try {
        OdometryStepConfig config;
        const std::vector<SwerveModuleLocation> locations = toModuleLocations(toNumbers(environment, moduleLocations));
        if (locations.empty() || !readStepConfig(environment, configValues, config))
            return 0;
        return registerNativeObject(std::make_shared<NativeSwerveStepBuilder>(locations, config, toNumbers(environment, forwardKinematics)));
    } catch (...) {
        return 0;
    }
}

/**
 * @return the fits of the steps between the samples, as SwerveStepArrays lays them out, or null if the builder does not exist, the
 * arrays cannot be read or anything fails
 */
JNIEXPORT jdoubleArray JNICALL Java_com_levyishai_gtsamlocalizer_jni_GTSAMLocalizerJNI_fitSwerveSteps(
        JNIEnv *environment, jclass, jlong handle, jdoubleArray configValues, jdoubleArray sampleValues, jint sampleCount) {
    try {
        const std::shared_ptr<NativeSwerveStepBuilder> native = acquireNativeObject<NativeSwerveStepBuilder>(handle);
        OdometryStepConfig config;
        if (native == nullptr || sampleValues == nullptr || sampleCount < 0 || !readStepConfig(environment, configValues, config))
            return nullptr;
        std::lock_guard<std::mutex> lock(native->mutex);
        const jsize valueCount = environment->GetArrayLength(sampleValues);
        native->sampleValues.resize(static_cast<size_t>(valueCount));
        if (valueCount > 0)
            environment->GetDoubleArrayRegion(sampleValues, 0, valueCount, native->sampleValues.data());
        if (!SwerveStepArrays::decodeSamples(native->sampleValues.data(), native->sampleValues.size(), static_cast<size_t>(sampleCount),
                                             native->builder.getModuleCount(), native->samples))
            return nullptr;
        native->builder.setConfig(config);
        native->fits.clear();
        native->builder.fitSamples(native->samples, native->fits);
        SwerveStepArrays::encodeFits(native->builder, native->fits, native->fitValues);
        const jdoubleArray fitValues = environment->NewDoubleArray(static_cast<jsize>(native->fitValues.size()));
        if (fitValues != nullptr)
            environment->SetDoubleArrayRegion(fitValues, 0, static_cast<jsize>(native->fitValues.size()), native->fitValues.data());
        return fitValues;
    } catch (...) {
        return nullptr;
    }
}

/**
 * @return whether the builder exists and took the note that the gyro is about to be set
 */
JNIEXPORT jboolean JNICALL Java_com_levyishai_gtsamlocalizer_jni_GTSAMLocalizerJNI_expectSwerveGyroJump(
        JNIEnv *environment, jclass, jlong handle, jdoubleArray configValues, jdouble timeSeconds) {
    try {
        const std::shared_ptr<NativeSwerveStepBuilder> native = acquireNativeObject<NativeSwerveStepBuilder>(handle);
        OdometryStepConfig config;
        if (native == nullptr || !readStepConfig(environment, configValues, config))
            return JNI_FALSE;
        std::lock_guard<std::mutex> lock(native->mutex);
        native->builder.setConfig(config);
        native->builder.expectGyroJump(timeSeconds);
        return JNI_TRUE;
    } catch (...) {
        return JNI_FALSE;
    }
}

JNIEXPORT void JNICALL Java_com_levyishai_gtsamlocalizer_jni_GTSAMLocalizerJNI_destroySwerveStepBuilder(JNIEnv *, jclass, jlong handle) {
    try {
        unregisterNativeObject<NativeSwerveStepBuilder>(handle);
    } catch (...) {
    }
}
}
