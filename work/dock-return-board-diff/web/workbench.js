--- 

+++ 

@@ -3784,5 +3784,6 @@

         }
         if (dock.return) {
-          lines.push(`  返航: ${dock.return.mode} · ${dock.return.speed_m_s} m/s`
+          const returnLabel = dock.return_mode === "line_v2" ? "V2 直线倒车" : dock.return.mode;
+          lines.push(`  返航: ${returnLabel} · ${dock.return.speed_m_s} m/s`
             + ` · 上限 ${dock.return.max_distance_m} m`
             + ` · 容差 ${dock.return.tolerance_m} m`