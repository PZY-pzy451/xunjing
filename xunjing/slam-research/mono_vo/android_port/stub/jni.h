// Minimal host syntax-check stub for loop_closure_jni.cpp (NOT the real JNI ABI).
#pragma once
#include <cstddef>
typedef int jint;
typedef long jlong;
typedef double jdouble;
typedef float jfloat;
typedef signed char jbyte;
typedef int jsize;
struct _jobject;
typedef _jobject* jobject;
typedef jobject jclass;
typedef jobject jstring;
#define JNIEXPORT
#define JNICALL
struct JNIEnv {
  const char* GetStringUTFChars(jstring, void*) { return ""; }
  void ReleaseStringUTFChars(jstring, const char*) {}
  jstring NewStringUTF(const char*) { return nullptr; }
};
