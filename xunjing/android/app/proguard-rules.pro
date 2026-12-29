# No obfuscation is enabled for the 0.1.0 scaffold (minifyEnabled false).
# JNI entry points are resolved from Java class/method names; if R8 is enabled later,
# keep com.xunjing.slam.NativeBridge and its native methods.
-keep class com.xunjing.slam.NativeBridge { *; }
