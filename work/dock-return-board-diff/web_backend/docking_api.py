--- 

+++ 

@@ -10,4 +10,5 @@

 from simple_follower_ros2.docking_debug import (
     FIELDS, GROUPS, validate_config)
+from simple_follower_ros2.topology import ID_PATTERN
 from simple_follower_ros2.topology import graph_to_dict
 from simple_follower_ros2.web_backend.site_service import ApiError
@@ -50,8 +51,20 @@

         runtime = status.get('docking')
         runtime_age = time.time() - (runtime or {}).get('updated_at', 0)
+        docks = []
+        if site_service is not None:
+            try:
+                graph = (await asyncio.to_thread(site_service.get_graph))['graph']
+                docks = [{'id': node.id, 'label': node.label,
+                          'ready': bool(node.docking and node.docking.profile_id
+                                        and node.docking.profile_revision is not None),
+                          'strategy': node.docking.forward_strategy if node.docking else ''}
+                         for node in graph.nodes if node.kind == 'dock']
+            except ApiError:
+                pass
         return web.json_response({
             **settings.snapshot(), 'fields': fields_payload(),
             'groups': [{'id': key, 'label': label} for key, label in GROUPS],
             'runtime': runtime, 'runtime_fresh': 0 <= runtime_age < 2.,
+            'docks': docks,
             'robot': {key: status.get(key) for key in
                       ('state', 'mode', 'teleop_claimed', 'estop_active')}},
@@ -79,4 +92,24 @@

         return accepted(command, request_id=request_id,
                         message='等待控制线程应用')
+
+    async def select_dock(request):
+        blocked = require(request, 'operator')
+        if blocked is not None:
+            return blocked
+        if not idle():
+            return error('请先停止任务和手动驾驶再切换码头')
+        try:
+            payload = await request.json()
+            dock_id = payload.get('dock_id') if isinstance(payload, dict) else None
+            if not isinstance(dock_id, str) or (dock_id and not ID_PATTERN.fullmatch(dock_id)):
+                return error('码头 ID 无效', 400)
+        except (ValueError, TypeError):
+            return error('请求格式无效', 400)
+        request_id = uuid.uuid4().hex
+        command = submit('docking_select', json.dumps(
+            {'dock_id': dock_id, 'request_id': request_id}, separators=(',', ':')))
+        if isinstance(command, web.Response):
+            return command
+        return accepted(command, request_id=request_id)
 
     async def detector(request):
@@ -227,4 +260,5 @@

         '/api/v1/dock-profiles/{profile_id}', get_profile)
     app.router.add_put('/api/v1/docking/config', put_config)
+    app.router.add_post('/api/v1/docking/target', select_dock)
     app.router.add_get('/api/v1/docking/camera.jpg', camera)
     app.router.add_get('/api/v1/docking/report', report)