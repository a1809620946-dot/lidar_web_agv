--- 

+++ 

@@ -20,5 +20,6 @@

 from simple_follower_ros2.data_store import Conflict, NotFound
 from simple_follower_ros2.docking_debug import (
-    FIELDS as DOCKING_FIELDS, FORWARD_STRATEGY, LINE_FIELDS, LINE_STRATEGY,
+    DEFAULTS as DOCKING_DEFAULTS, FIELDS as DOCKING_FIELDS, FORWARD_STRATEGY,
+    LINE_FIELDS, LINE_STRATEGY,
 )
 from simple_follower_ros2.docking_geometry import target_from_gap
@@ -519,5 +520,5 @@

                 'code': 'DOCK_RETURN_MODE_INVALID',
                 'message': '返航方式只能是 ' + ' 或 '.join(DOCK_RETURN_MODES)})
-        if (dock is not None
+        if (dock is not None and dock.forward_strategy != LINE_STRATEGY
                 and dock.return_policy.mode == 'visual_reverse_experiment'):
             if dock.return_policy.scene != 'lab_clear_corridor':
@@ -571,5 +572,5 @@

                         'code': 'DOCK_CONFIG_INVALID',
                         'message': '绑定的精停配置缺少标签 ID／边长，请重新绑定'})
-                missing = sorted(set(DOCKING_FIELDS) - set(params))
+                missing = sorted(set(DOCKING_FIELDS) - set(params) - {'v2_return_speed'})
                 if missing:
                     blockers.append({
@@ -599,4 +600,13 @@

                     'code': error.code,
                     'message': str(error)}]
+        line_return = dock is not None and dock.forward_strategy == LINE_STRATEGY
+        return_policy = None if dock is None else dock.return_policy.to_dict()
+        if line_return:
+            return_policy.update(
+                mode=LINE_STRATEGY, scene=None, rotation_policy=None,
+                turn_yaw=None, speed_m_s=(profile or {}).get('params', {}).get(
+                    'v2_return_speed', DOCKING_DEFAULTS['v2_return_speed']))
+        experimental_return = bool(
+            return_policy and return_policy['mode'] == 'visual_reverse_experiment')
         return {
             'node_id': node.id,
@@ -617,29 +627,20 @@

                                  else round(math.degrees(dock.handover_yaw), 3)),
             'wait_timeout_s': None if dock is None else dock.wait_timeout_s,
-            'return': None if dock is None else dock.return_policy.to_dict(),
-            'return_mode': None if dock is None else dock.return_policy.mode,
-            'experimental_return': bool(
-                dock is not None
-                and dock.return_policy.mode == 'visual_reverse_experiment'),
-            # Plan 79 §7.1: the experiment must never read as "rear clear".
-            'rear_observation_available': (
-                False if dock is not None
-                and dock.return_policy.mode == 'visual_reverse_experiment'
-                else None),
-            'rear_policy': (
-                'lab_clear_corridor' if dock is not None
-                and dock.return_policy.mode == 'visual_reverse_experiment'
-                else None),
-            'rotation_policy': (None if dock is None
-                                else dock.return_policy.rotation_policy),
-            'turn_yaw': None if dock is None else dock.return_policy.turn_yaw,
+            'return': return_policy,
+            'return_mode': return_policy and return_policy['mode'],
+            'experimental_return': experimental_return,
+            'rear_observation_available': False if experimental_return else None,
+            'rear_policy': ('lidar' if line_return else
+                            'lab_clear_corridor' if experimental_return else None),
+            'rotation_policy': return_policy and return_policy['rotation_policy'],
+            'turn_yaw': return_policy and return_policy['turn_yaw'],
             'turn_yaw_deg': (
-                None if dock is None or dock.return_policy.turn_yaw is None
-                else round(math.degrees(dock.return_policy.turn_yaw), 3)),
+                None if return_policy is None or return_policy['turn_yaw'] is None
+                else round(math.degrees(return_policy['turn_yaw']), 3)),
             'mode_notice': (
+                'V2 沿交接轴线倒车，使用后方雷达保护'
+                if line_return else
                 '视觉倒退实验模式，后方不探测；退出通道须由现场保持空闲'
-                if dock is not None
-                and dock.return_policy.mode == 'visual_reverse_experiment'
-                else None),
+                if experimental_return else None),
             'snapshot_hash': snapshot_hash,
             'snapshot_ready': dock_snapshot_value is not None,