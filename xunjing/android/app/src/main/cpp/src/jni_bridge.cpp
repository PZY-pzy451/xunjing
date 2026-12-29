// JNI glue for com.xunjing.slam.NativeBridge.
//
// The function names below are statically registered by the JVM as
// Java_com_xunjing_slam_NativeBridge_<method>. Keep them in sync with
// app/src/main/java/com/xunjing/slam/NativeBridge.java.
#include <jni.h>

#include "xunjing/slam/native_info.h"

extern "C" JNIEXPORT jstring JNICALL
Java_com_xunjing_slam_NativeBridge_nativeInfo(JNIEnv* env, jclass /*clazz*/) {
    const std::string info = xunjing::slam::nativeInfo();
    return env->NewStringUTF(info.c_str());
}

extern "C" JNIEXPORT jint JNICALL
Java_com_xunjing_slam_NativeBridge_nativeTargetApi(JNIEnv* /*env*/, jclass /*clazz*/) {
    return static_cast<jint>(xunjing::slam::targetApiLevel());
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_xunjing_slam_NativeBridge_slamCoreAvailable(JNIEnv* /*env*/, jclass /*clazz*/) {
    return xunjing::slam::slamCoreAvailable() ? JNI_TRUE : JNI_FALSE;
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_xunjing_slam_NativeBridge_slamHardwareReady(JNIEnv* /*env*/, jclass /*clazz*/) {
    return xunjing::slam::slamHardwareReady() ? JNI_TRUE : JNI_FALSE;
}
