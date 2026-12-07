--- 

+++ 

@@ -3408,4 +3408,14 @@

                 phase='DOCK_GATE_ALIGN')
             return
+        try:
+            mission = DockMission(snapshot, mission_id=self.mission_id)
+            mission.begin_align(
+                (pose.x, pose.y, pose.yaw),
+                (odom['x'], odom['y'], odom['yaw']), time.monotonic())
+        except (DockMissionError, TypeError, ValueError) as error:
+            self._fail_dock_mission(
+                'DOCK_CONFIG_INVALID', f'码头快照无法执行: {error}',
+                phase='DOCK_GATE_ALIGN')
+            return
         # Plan 70 §7.4 / plan 72 F2: the return must be provably executable
         # *before* the vehicle drives into the workbench.  Plan 79 changes the
@@ -3413,7 +3423,5 @@

         # field procedure, so a rear sweep is not a precondition -- but the
         # absence of rear observation is recorded as a fact, never as "clear".
-        snapshot_mode = str(
-            (snapshot.get('return') or {}).get('mode') or '')
-        if snapshot_mode == 'visual_reverse_experiment':
+        if mission.context.experimental_return:
             self._trace_event(
                 'dock_visual_precheck', mission_id=self.mission_id,
@@ -3448,5 +3456,5 @@

         else:
             rear_ok, rear_code, rear_message, rear_evidence = \
-                self._dock_return_precheck()
+                self._dock_return_precheck(mission.context)
             self._trace_event(
                 'dock_return_precheck', mission_id=self.mission_id,
@@ -3459,14 +3467,4 @@

                     phase='DOCK_GATE_ALIGN')
                 return
-        try:
-            mission = DockMission(snapshot, mission_id=self.mission_id)
-            mission.begin_align(
-                (pose.x, pose.y, pose.yaw),
-                (odom['x'], odom['y'], odom['yaw']), time.monotonic())
-        except (DockMissionError, TypeError, ValueError) as error:
-            self._fail_dock_mission(
-                'DOCK_CONFIG_INVALID', f'码头快照无法执行: {error}',
-                phase='DOCK_GATE_ALIGN')
-            return
         self.dock_mission = mission
         try:
@@ -4533,5 +4531,5 @@

         return status
 
-    def _rear_status(self):
+    def _rear_status(self, distance=REAR_STOP_DISTANCE_M):
         """Rear-sweep verdict for the reverse return (plan 72 F2, plan-76 R1/R2).
 
@@ -4576,5 +4574,5 @@

                 scan.ranges, scan.angle_min, scan.angle_increment,
                 scan.range_min, scan.range_max,
-                distance=REAR_STOP_DISTANCE_M,
+                distance=distance,
                 half_angle=REAR_HALF_ANGLE_RAD)
         except (AttributeError, TypeError, ValueError) as error:
@@ -4584,8 +4582,8 @@

         return status
 
-    def _rear_clear(self):
+    def _rear_clear(self, distance=REAR_STOP_DISTANCE_M):
         """``(ok, code, reason)`` for the reverse sweep, with the cause kept."""
 
-        status = self._rear_status()
+        status = self._rear_status(distance)
         if not status['ok']:
             return (False, status['code'] or 'RETURN_OBSERVATION_INVALID',
@@ -4596,5 +4594,11 @@

         return True, '', ''
 
-    def _dock_return_precheck(self):
+    @staticmethod
+    def _rear_return_distance(context):
+        if context and context.forward_strategy == 'line_v2':
+            return REAR_STOP_DISTANCE_M + context.line_return_braking_distance
+        return REAR_STOP_DISTANCE_M
+
+    def _dock_return_precheck(self, context=None):
         """Plan 70 §7.4: prove the return before driving into the workbench.
 
@@ -4611,5 +4615,5 @@

             return (False, 'RETURN_POSE_INVALID',
                     '里程计数据过期，返航不可执行', evidence)
-        status = self._rear_status()
+        status = self._rear_status(self._rear_return_distance(context))
         evidence.update({
             'rear_ok': bool(status['ok']),
@@ -4664,5 +4668,6 @@

             return
         odom = self._paired_odom_pose(self._pose_stamp)
-        rear_clear, rear_code, rear_reason = self._rear_clear()
+        rear_clear, rear_code, rear_reason = self._rear_clear(
+            self._rear_return_distance(mission.context))
         result = mission.return_step(
             now, (pose.x, pose.y, pose.yaw),