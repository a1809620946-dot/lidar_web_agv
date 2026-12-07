--- 

+++ 

@@ -44,5 +44,7 @@

 
 from simple_follower_ros2.docking_debug import (
+    DEFAULTS as DOCKING_DEFAULTS,
     FORWARD_STRATEGY,
+    LINE_BRAKE,
     LINE_FIELDS,
     LINE_STRATEGY,
@@ -52,4 +54,6 @@

     validate_config,
 )
+from simple_follower_ros2.navigation_controller import SegmentConfig, track_segment
+from simple_follower_ros2.path_guidance import brake_bound
 
 SNAPSHOT_SCHEMA = 's100.dock-snapshot/1'
@@ -308,5 +312,5 @@

         raise DockMissionError('码头任务快照的精停策略无效')
     if strategy == LINE_STRATEGY:
-        if not LINE_FIELDS.issubset(params):
+        if not (LINE_FIELDS - {'v2_return_speed'}).issubset(params):
             raise DockMissionError('精停 V2 缺少已绑定的动力参数，请重新绑定码头')
         try:
@@ -555,5 +559,15 @@

         """True for the plan-79 front-camera reverse experiment."""
 
-        return self.return_policy.get('mode') == 'visual_reverse_experiment'
+        return (self.forward_strategy != LINE_STRATEGY
+                and self.return_policy.get('mode') == 'visual_reverse_experiment')
+
+    @property
+    def line_return_speed(self):
+        return float(self.profile_params.get(
+            'v2_return_speed', DOCKING_DEFAULTS['v2_return_speed']))
+
+    @property
+    def line_return_braking_distance(self):
+        return brake_bound(self.line_return_speed, LINE_BRAKE)
 
     @property
@@ -596,8 +610,7 @@

         self.return_run_id = ''
         self.return_path = None
-        #: Known from the start for the experiment, so the page can show the
-        #: eight-segment chain before the retreat actually begins.
-        self.return_mode = ('visual_reverse'
-                            if self.context.experimental_return else None)
+        self.return_mode = (
+            LINE_STRATEGY if self.context.forward_strategy == LINE_STRATEGY
+            else 'visual_reverse' if self.context.experimental_return else None)
         self.return_started_at = None
         self.return_distance = 0.0
@@ -1355,5 +1368,14 @@

         self.return_mode = 'straight' if path.straight and aligned_chord else 'path_follow'
         self._return_pose_capture = None
-        if path.straight and not aligned_chord:
+        if self.context.forward_strategy == LINE_STRATEGY:
+            self.return_mode = LINE_STRATEGY
+            axis_offset = abs(wrap_angle(chord_heading - self.handover_odom[2]))
+            if not path.straight or axis_offset > math.radians(10.):
+                self.fail('RETURN_POSE_INVALID', '入港轨迹偏离交接轴线，无法直线倒车')
+                return False, 'RETURN_POSE_INVALID', self.message
+            if math.hypot(dx, dy) <= self.context.line_return_braking_distance:
+                self.fail('RETURN_DISTANCE_LIMIT', '可用返航距离小于所设速度的停车距离')
+                return False, 'RETURN_DISTANCE_LIMIT', self.message
+        elif path.straight and not aligned_chord:
             # Terminal-pose docking can leave a shallow S curve whose chord
             # passes the straightness test but whose endpoint headings differ.
@@ -1488,4 +1510,7 @@

                           message=self.failure['message'])
             return result
+
+        if self.return_mode == LINE_STRATEGY:
+            return self._return_line_step(result, odom, now)
 
         if remaining <= tolerance:
@@ -1557,4 +1582,35 @@

             w = max(-bound, min(bound, w))
         result.update(v=-magnitude, w=w)
+        return result
+
+    def _return_line_step(self, result, odom, now):
+        policy = self.context.return_policy
+        speed = self.context.line_return_speed
+        start = self.final_odom[:2]
+        goal = self.handover_odom[:2]
+        length = math.dist(start, goal)
+        direction = math.atan2(goal[1]-start[1], goal[0]-start[0])
+        reference = (goal[0]+.18*math.cos(direction), goal[1]+.18*math.sin(direction))
+        corridor = min(.05, policy['max_lateral_error_m'])
+        segment = track_segment(
+            (odom[0], odom[1], wrap_angle(odom[2]+math.pi)), start, reference,
+            SegmentConfig(lookahead_m=.18, approach_radius_m=0.,
+                          max_linear_m_s=speed,
+                          max_angular_rad_s=policy['max_angular_rad_s'],
+                          corridor_m=corridor))
+        remaining = length - segment.along_m
+        result.update(remaining=round(remaining, 4),
+                      lateral=round(segment.cross_track_m, 4))
+        if (segment.failed or abs(segment.heading_error_rad) > math.radians(25.)
+                or segment.linear + 1e-9 < speed):
+            self.fail('RETURN_CORRIDOR_DEVIATION', '直线返航偏差超限，已停车')
+            result.update(code=self.failure['code'], message=self.failure['message'])
+        elif remaining <= max(policy['tolerance_m'] * .5,
+                              self.context.line_return_braking_distance):
+            self._set_phase('RETURN_STOP_CONFIRM', now)
+            result.update(phase=self.phase, done=True)
+        else:
+            # The reverse travel heading has the same angular sign as body yaw.
+            result.update(v=-speed, w=segment.angular)
         return result
 