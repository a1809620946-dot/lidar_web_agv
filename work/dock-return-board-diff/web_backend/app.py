--- 

+++ 

@@ -416,7 +416,9 @@

                     return reject('近距调试确认必须为布尔值', 400)
                 debug_revision = body.get('revision')
-                if (isinstance(debug_revision, bool) or not isinstance(debug_revision, int)
-                        or debug_revision != docking_settings.snapshot()['revision']):
+                if isinstance(debug_revision, bool) or not isinstance(debug_revision, int):
                     return reject('参数版本已变化，请刷新确认', 409)
+                dock_id = body.get('dock_id', '')
+                if not isinstance(dock_id, str) or len(dock_id) > 64:
+                    return reject('码头 ID 无效', 400)
             except (ValueError, TypeError):
                 return reject('请求格式无效', 400)
@@ -426,4 +428,9 @@

         if debug:
             runtime = status.get('docking') or {}
+            active_dock = runtime.get('debug_dock_id', '')
+            revision = (runtime.get('revision') if active_dock
+                        else docking_settings.snapshot()['revision'])
+            if dock_id != active_dock or debug_revision != revision:
+                return reject('调试码头或参数版本已变化，请刷新确认', 409)
             if time.time() - runtime.get('updated_at', 0) > 2.:
                 return reject('控制器状态已过期', 409)
@@ -461,4 +468,6 @@

             if strategy == LINE_STRATEGY:
                 start_payload['strategy'] = strategy
+            if dock_id:
+                start_payload['dock_id'] = dock_id
             command = submit('docking_start', json.dumps(
                 start_payload, separators=(',', ':')))