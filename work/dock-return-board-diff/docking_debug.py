--- 

+++ 

@@ -141,4 +141,6 @@

     'v2_near_distance': FieldSpec(
         .20, .05, .60, .01, '距目标剩余多少时进入近段', 'line_v2', 'm'),
+    'v2_return_speed': FieldSpec(
+        .03, .005, .20, .005, 'V2 直线返航速度', 'line_v2', 'm/s'),
 
     'target_distance': FieldSpec(
@@ -215,7 +217,12 @@

         raise ValueError('参数必须为对象')
     keys = set(value)
+    if keys in (set(FIELDS) - {'v2_return_speed'},
+                set(FIELDS) - {'v2_return_speed', 'min_linear'}):
+        config, _ = migrate_config({**value, 'v2_return_speed': DEFAULTS['v2_return_speed']})
+        return config, True
     if keys in (set(FIELDS) - LINE_FIELDS, set(FIELDS) - LINE_FIELDS - {'min_linear'}):
         value = {**value, 'v2_far_speed': value['max_linear'],
-                 'v2_near_speed': value['final_max_linear'], 'v2_near_distance': .20}
+                 'v2_near_speed': value['final_max_linear'], 'v2_near_distance': .20,
+                 'v2_return_speed': DEFAULTS['v2_return_speed']}
         config, _migrated = migrate_config(value)
         return config, True