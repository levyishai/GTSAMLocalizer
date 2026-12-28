/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#include "gtsamlocalizer/MessageLocalizer.h"
#include "gtsamlocalizer/Version.h"
#include "gtsamlocalizer/WireFormat.h"

#include <jni.h>

#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

/*
 * The JNI glue: it only converts between Java byte arrays and MessageLocalizer, with no logic of its own. Every function catches every C++
 * exception, so none reaches the JVM: a failure gives 0, an empty array, or a FAULT result. Handles are opaque IDs backed by a synchronized
 * registry of shared pointers, so invalid, stale, or concurrently destroyed handles cannot cause use-after-free or double-free. Strings
 * cross as UTF-8 byte arrays, because JNI's own strings need modified UTF-8.
 */
namespace {
    using namespace gtsamlocalizer;

    /** A localizer and the lock that serializes the calls on it, which may come from more than one Java thread. */
    struct NativeLocalizer {
        std::mutex mutex;
        std::unique_ptr<MessageLocalizer> localizer;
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
}
