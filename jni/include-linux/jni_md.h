/* This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/. */

#ifndef GTSAMLOCALIZER_JNI_MD_H
#define GTSAMLOCALIZER_JNI_MD_H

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
