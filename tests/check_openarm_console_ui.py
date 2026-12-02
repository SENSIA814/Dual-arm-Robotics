"""Render a real SSH-connected UI offscreen and check selection/disconnect states."""
import json
import os
from pathlib import Path
import sys
import time

os.environ['QT_QPA_PLATFORM']='offscreen'
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import QApplication
from openarm_console.app import Console,STYLE


app=QApplication([])
app.setStyle('Fusion')
app.setStyleSheet(STYLE)
window=Console(auto_connect=True)
window.resize(1680,1040)
window.show()
errors=[]


def verify():
    try:
        assert window.fresh_connection(),'No live SSH snapshot'
        assert window.table.rowCount()==16
        assert window.metric_values['motors'].text()=='16 / 16'
        assert not window.zero_button.isEnabled(),'Zero enabled without selection'
        window.select_joints()
        assert len(window.checked)==14
        assert all(mid!=8 for bus,mid in window.checked)
        assert window.zero_button.isEnabled()
        window.scope.setCurrentIndex(1)
        assert window.table.rowCount()==8
        assert len(window.checked)==14,'Filtered view lost selected targets'
        window.scope.setCurrentIndex(0)
        window.clear_selection()
        assert not window.zero_button.isEnabled()
        window.grab().save(str(ROOT/'openarm_console/log/ui_live.png'))
        window.last_update=time.monotonic()-5
        window.render()
        assert not window.zero_button.isEnabled()
        assert window.metric_values['motors'].text()=='0 / 16'
        window.disconnect_ssh()
        window.render()
        assert not window.zero_button.isEnabled()
        print('UI passed: 16 live motors, 14-joint selection, gripper exclusion, filters, stale/disconnect lockout',flush=True)
    except Exception as exc:
        errors.append(str(exc));print('UI FAILED',repr(exc),flush=True)
    finally:
        if window.worker:window.worker.stopping=True
        QTimer.singleShot(3000,app.quit)


QTimer.singleShot(9000,verify)
app.exec_()
if window.worker:window.worker.wait(3000)
raise SystemExit(1 if errors else 0)
