// v24-A JNI bridge: com.xunjing.slam.CharucoNative -> libcharuco_calib.so
// Pure ChArUco (OpenCV 4.10 objdetect/aruco + calib3d) + no Android/JNI logic in core.
#include <jni.h>

#include <string>
#include <vector>

#include "charuco_core.hpp"

namespace {

std::string toStd(JNIEnv* env, jstring js) {
    if (js == nullptr) return "";
    const char* c = env->GetStringUTFChars(js, nullptr);
    if (c == nullptr) return "";
    std::string s(c);
    env->ReleaseStringUTFChars(js, c);
    return s;
}

std::vector<std::string> toStringArray(JNIEnv* env, jobjectArray arr) {
    std::vector<std::string> out;
    if (arr == nullptr) return out;
    const jsize n = env->GetArrayLength(arr);
    out.reserve(static_cast<size_t>(n));
    for (jsize i = 0; i < n; ++i) {
        jstring s = static_cast<jstring>(env->GetObjectArrayElement(arr, i));
        out.push_back(toStd(env, s));
        if (s) env->DeleteLocalRef(s);
    }
    return out;
}

std::vector<double> toDoubleVec(JNIEnv* env, jdoubleArray arr) {
    std::vector<double> out;
    if (arr == nullptr) return out;
    const jsize n = env->GetArrayLength(arr);
    out.resize(static_cast<size_t>(n));
    if (n > 0) env->GetDoubleArrayRegion(arr, 0, n, out.data());
    return out;
}

}  // namespace

extern "C" JNIEXPORT jstring JNICALL
Java_com_xunjing_slam_CharucoNative_nativeVersion(JNIEnv* env, jclass /*clazz*/) {
    return env->NewStringUTF(xunjing::charuco::versionString().c_str());
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_xunjing_slam_CharucoNative_nativeCalibrateCharuco(
        JNIEnv* env, jclass /*clazz*/,
        jobjectArray jpaths, jint squaresX, jint squaresY,
        jfloat squareLength, jfloat markerLength, jstring jdictionary, jboolean legacyPattern) {
    std::vector<std::string> paths = toStringArray(env, jpaths);
    const std::string dict = toStd(env, jdictionary);
    const xunjing::charuco::BoardConfig board = xunjing::charuco::makeBoard(
            static_cast<int>(squaresX), static_cast<int>(squaresY),
            static_cast<float>(squareLength), static_cast<float>(markerLength),
            dict, legacyPattern == JNI_TRUE);
    xunjing::charuco::CalibResult r = xunjing::charuco::calibrate(paths, board);
    const std::string json = xunjing::charuco::calibrateToJson(r);
    return env->NewStringUTF(json.c_str());
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_xunjing_slam_CharucoNative_nativeDetectBoard(
        JNIEnv* env, jclass /*clazz*/,
        jstring jpath, jint squaresX, jint squaresY,
        jfloat squareLength, jfloat markerLength, jstring jdictionary, jboolean legacyPattern,
        jdoubleArray jK, jdoubleArray jD) {
    const std::string path = toStd(env, jpath);
    const std::string dict = toStd(env, jdictionary);
    const xunjing::charuco::BoardConfig board = xunjing::charuco::makeBoard(
            static_cast<int>(squaresX), static_cast<int>(squaresY),
            static_cast<float>(squareLength), static_cast<float>(markerLength),
            dict, legacyPattern == JNI_TRUE);
    std::vector<double> K = toDoubleVec(env, jK);
    std::vector<double> D = toDoubleVec(env, jD);
    const bool haveK = K.size() == 9 && D.size() >= 4;
    xunjing::charuco::FrameResult r = xunjing::charuco::detectAndPose(
            path, board, haveK ? K.data() : nullptr, D);
    const std::string json = xunjing::charuco::frameToJson(r);
    return env->NewStringUTF(json.c_str());
}
