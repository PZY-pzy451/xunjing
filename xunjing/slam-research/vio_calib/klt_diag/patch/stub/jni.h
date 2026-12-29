// Minimal host syntax-check stub for the patched klt_relrot_jni.cpp (NOT the real JNI ABI).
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
typedef jobject jarray;
typedef jarray jbyteArray;
typedef jarray jfloatArray;
typedef jarray jdoubleArray;
typedef jarray jintArray;
typedef jarray jlongArray;
#define JNIEXPORT
#define JNICALL
struct JNIEnv {
  jsize GetArrayLength(jarray) { return 0; }
  void GetByteArrayRegion(jbyteArray, jsize, jsize, jbyte*) {}
  void GetDoubleArrayRegion(jdoubleArray, jsize, jsize, jdouble*) {}
  void GetLongArrayRegion(jlongArray, jsize, jsize, jlong*) {}
  void GetIntArrayRegion(jintArray, jsize, jsize, jint*) {}
  void SetFloatArrayRegion(jfloatArray, jsize, jsize, const jfloat*) {}
  jfloatArray NewFloatArray(jsize) { return nullptr; }
  jstring NewStringUTF(const char*) { return nullptr; }
};
