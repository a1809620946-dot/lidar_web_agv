--- 

+++ 

@@ -32,4 +32,5 @@

     'docking_config',
     'docking_start',
+    'docking_select',
     'docking_detector',
     'docking_calibration',
@@ -173,5 +174,5 @@

 
         action = _validate_action(action)
-        if action in ('docking_config', 'docking_calibration'):
+        if action in ('docking_config', 'docking_calibration', 'docking_start'):
             if not isinstance(value, str) or len(value) > 4096:
                 raise InvalidCommand('精停参数必须为不超过 4096 字符的 JSON')