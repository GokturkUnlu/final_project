# PuduOS SDK - keep all SDK classes
-keep class com.pudutech.** { *; }
-dontwarn com.pudutech.**

# Java-WebSocket
-keep class org.java_websocket.** { *; }
-dontwarn org.java_websocket.**

# Gson
-keep class com.google.gson.** { *; }
-keepattributes Signature
-keepattributes *Annotation*

# Protobuf
-keep class com.google.protobuf.** { *; }
