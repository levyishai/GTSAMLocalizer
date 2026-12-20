#ifndef FRCGTSAMLOCALIZER_JNI_MD_H
#define FRCGTSAMLOCALIZER_JNI_MD_H

/*
 * The platform part of the JNI headers for Linux, for building the JNI library with a JDK of another platform (jni.h is the same on every
 * platform): the RoboRIO and ARM64 libraries are cross-compiled. These are the types and calling conventions the JNI specification fixes
 * for Linux.
 */
#define JNIEXPORT __attribute__((visibility("default")))
#define JNIIMPORT __attribute__((visibility("default")))
#define JNICALL

typedef int jint;
typedef long long jlong;
typedef signed char jbyte;

#endif
