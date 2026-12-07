--- 

+++ 

@@ -124,4 +124,5 @@

         # the live debug page settings.  ``None`` means the manual debug mode.
         self._mission = None
+        self._debug_dock = None
         #: True when *this mission* started the ArUco child; only that child is
         #: stopped when the mission ends (never an operator's own detector).
@@ -174,5 +175,5 @@

         """
 
-        mission = self._mission
+        mission = self._mission or self._debug_dock
         if mission is None:
             return self.settings.snapshot()
@@ -186,7 +187,8 @@

 
     def _calibration_view(self):
-        if self._mission is None:
+        context = self._mission or self._debug_dock
+        if context is None:
             return self.settings.calibration_snapshot()
-        calibration = dict(self._mission.get('calibration') or {})
+        calibration = dict(context.get('calibration') or {})
         calibration.setdefault('status', 'none')
         calibration.setdefault('model', None)
@@ -486,13 +488,14 @@

             target_z = s['config']['target_distance']
         frozen_direct_distance = False
-        if self._mission is not None:
+        context = self._mission or self._debug_dock
+        if context is not None:
             # The mission executes the target frozen at binding time, not a
             # value recomputed from today's calibration file.
-            frozen = self._mission.get('target_z')
+            frozen = context.get('target_z')
             if frozen is not None:
                 target_z = float(frozen)
-                frozen_direct_distance = math.isclose(
+                frozen_direct_distance = self._mission is not None and math.isclose(
                     target_z, s['config']['target_distance'], rel_tol=0., abs_tol=1e-9)
-            valid = bool(self._mission.get('calibration_valid'))
+            valid = bool(context.get('calibration_valid'))
             status = 'valid' if valid else 'none'
         return {
@@ -775,4 +778,5 @@

             'detector_owned': self.child is not None or self._mission is not None,
             'mission_mode': self._mission is not None,
+            'debug_dock_id': (self._debug_dock or {}).get('node_id', ''),
             'detector_stopping': bool(self.stopping),
             'phase': self.phase,
@@ -858,4 +862,6 @@

                 if not idle:
                     raise ValueError('车辆忙碌，参数未应用')
+                if self._debug_dock is not None:
+                    raise ValueError('请先切回手动参数，再编辑已保存配置')
                 config, migrated = migrate_config(request['config'])
                 self.settings.save(config, request_id)
@@ -871,4 +877,6 @@

         if action == 'docking_calibration':
             try:
+                if self._debug_dock is not None:
+                    raise ValueError('所选码头使用绑定标定，请切回手动参数后标定')
                 self._calibration_command(json.loads(value))
             except (ValueError, KeyError, TypeError) as error:
@@ -877,4 +885,19 @@

                 self.calibration_message = str(error)
                 self.node._warn(f'标定未生效：{error}')
+            return
+        if action == 'docking_select':
+            request = json.loads(value)
+            request_id = request['request_id']
+            try:
+                if not idle or n.estop_active:
+                    raise ValueError('车辆忙碌或处于急停，调试码头未切换')
+                dock_id = request['dock_id']
+                self._debug_dock = self._bound_debug_dock(dock_id) if dock_id else None
+                self.entry.reset()
+                self.sample = None
+                self.result = None
+                self._note_operation(request_id, 'applied', '调试码头已切换')
+            except ValueError as error:
+                self._note_operation(request_id, 'rejected', str(error))
             return
         if not idle:
@@ -908,4 +931,35 @@

     # Start, prepare, run
     # ------------------------------------------------------------------
+    def _bound_debug_dock(self, node_id):
+        from simple_follower_ros2.data_store import NotFound
+
+        store = self.node.site_store
+        active = store.active_map() if store is not None else None
+        if not active:
+            raise ValueError('请先激活拓扑地图')
+        graph = store.get_graph(active['id'], active['revision'])
+        node = next((node for node in graph.nodes if node.id == node_id
+                     and node.kind == 'dock'), None)
+        dock = node.docking if node else None
+        if dock is None or not dock.profile_id or dock.profile_revision is None:
+            raise ValueError('请先在拓扑编辑器绑定该码头的精停配置')
+        try:
+            profile = store.get_dock_profile(dock.profile_id, dock.profile_revision)
+        except NotFound as error:
+            raise ValueError('码头绑定版本不存在，请重新绑定') from error
+        calibration = profile.get('calibration') or {}
+        target = profile.get('target_z')
+        if profile['node_id'] != node_id or not isinstance(target, (int, float)) \
+                or not math.isfinite(target) or target <= 0.:
+            raise ValueError('码头绑定的停靠目标无效')
+        return self._mission_context({
+            'config': profile['params'], 'revision': profile['revision'],
+            'config_hash': profile['source_hash'], 'target_z': target,
+            'calibration_valid': calibration.get('status') == 'valid',
+            'calibration': calibration, 'node_id': node_id,
+            'forward_strategy': dock.forward_strategy,
+        }) | {'binding': (active['id'], active['revision'], graph.graph_revision,
+                          dock.profile_id, dock.profile_revision)}
+
     def _line_pose(self):
         try:
@@ -930,5 +984,15 @@

         self.result = None
         evaluation = self.evaluate()
-        if revision != self.settings.snapshot()['revision']:
+        selected = self._debug_dock
+        if payload.get('dock_id', '') != (selected or {}).get('node_id', ''):
+            return self._reject('STALE_CONFIG', '调试码头已变化，请刷新确认',
+                                request_id, evaluation)
+        if selected is not None:
+            try:
+                if selected['binding'] != self._bound_debug_dock(selected['node_id'])['binding']:
+                    raise ValueError('码头绑定或活动地图已变化，请重新选择码头')
+            except ValueError as error:
+                return self._reject('STALE_CONFIG', str(error), request_id, evaluation)
+        if revision != self._settings_view()['revision']:
             return self._reject('STALE_CONFIG', '参数版本已变更，请刷新后确认',
                                 request_id, evaluation)
@@ -952,5 +1016,5 @@

             return self._reject('ENTER_FINE_FAILED', '未能进入控制状态',
                                 request_id, evaluation)
-        s = self.settings.snapshot()
+        s = self._settings_view()
         run_config = dict(s['config'])
         info = self.geometry_info()
@@ -1559,4 +1623,5 @@

             'config_hash': settings_snapshot['config_hash'],
             'forward_strategy': getattr(self.run, 'strategy', ''),
+            'debug_dock_id': (self._debug_dock or {}).get('node_id', '') if self._mission is None else '',
             'effective_target_z': info.get('target_z'),
             'calibration_status': info.get('calibration_status'),