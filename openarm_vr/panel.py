"""Small native operator panel for the VR gate and motor enable services."""
import json
from pathlib import Path
import sys
import time
from PyQt5 import QtCore,QtWidgets
import rclpy
from std_msgs.msg import String
from std_srvs.srv import SetBool,Trigger


class Panel(QtWidgets.QWidget):
    def __init__(self,node):
        super().__init__();self.node=node;self.state={};self.received=0.;self.pending=[]
        self.setWindowTitle('OpenArm · VR 操作');self.resize(850,850)
        area=QtWidgets.QApplication.primaryScreen().availableGeometry();self.move(area.right()-900,area.top()+90)
        layout=QtWidgets.QVBoxLayout(self);layout.setContentsMargins(28,24,28,24);layout.setSpacing(18)
        title=QtWidgets.QLabel('OpenArm · VR 遥操作');title.setStyleSheet('font-size:26px;font-weight:bold');layout.addWidget(title)
        url=QtWidgets.QLabel('头显浏览器：https://192.168.1.160:4443');url.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse);layout.addWidget(url)
        self.summary=QtWidgets.QLabel('等待 VR 与机械臂状态');self.summary.setWordWrap(True);layout.addWidget(self.summary)
        self.message=QtWidgets.QLabel('');self.message.setWordWrap(True);layout.addWidget(self.message)
        self.arm=QtWidgets.QPushButton('① 使能电机 · 保持当前位置');self.arm.clicked.connect(lambda:self.call('motor',True));layout.addWidget(self.arm)
        self.start=QtWidgets.QPushButton('② 开启 VR 跟随');self.start.clicked.connect(lambda:self.call('vr',True));layout.addWidget(self.start)
        self.pause=QtWidgets.QPushButton('暂停 VR · 保持最后目标');self.pause.clicked.connect(lambda:self.call('vr',False));layout.addWidget(self.pause)
        self.disable=QtWidgets.QPushButton('失能 / 释放电机');self.disable.clicked.connect(lambda:self.call('motor',False));self.disable.setStyleSheet('background:#723341;color:#ffe3e8');layout.addWidget(self.disable)
        self.reset=QtWidgets.QPushButton('复位故障（仍未使能）');self.reset.clicked.connect(lambda:self.call('reset',False));layout.addWidget(self.reset)
        instructions=QtWidgets.QLabel('先松开两侧握持键和扳机，再开启 VR。\n\n按住左／右侧面握持键，移动或旋转对应手柄控制该侧机械臂。松开后保持；重新握持从当前位置接手。\n\n握持期间：食指扳机按下闭合夹爪，松开张开。\n\n当前 X/A 不触发自动回位。回 Home 使用 RViz 原有规划入口，先暂停 VR。\n\n手柄断流会停止跟随并保持，恢复后需重新开启 VR。失能或 SSH 断线会释放电机。')
        instructions.setWordWrap(True);layout.addWidget(instructions);layout.addStretch()
        self.reply=QtWidgets.QLabel('');self.reply.setWordWrap(True);layout.addWidget(self.reply)
        self.clients={'motor':node.create_client(SetBool,'/openarm/enable'),'vr':node.create_client(SetBool,'/openarm/vr/enable'),'reset':node.create_client(Trigger,'/openarm/reset_fault')}
        node.create_subscription(String,'/openarm/vr/status',self.update,10)
        self.timer=QtCore.QTimer();self.timer.timeout.connect(self.tick);self.timer.start(80)

    def update(self,msg):self.state=json.loads(msg.data);self.received=time.monotonic()
    def call(self,name,value):
        if name=='motor' and value:
            if QtWidgets.QMessageBox.question(self,'使能当前位置','将使能双臂和夹爪并保持当前位置；由你握持手柄开始跟随。',QtWidgets.QMessageBox.Yes|QtWidgets.QMessageBox.No,QtWidgets.QMessageBox.No)!=QtWidgets.QMessageBox.Yes:return
        client=self.clients[name]
        if not client.service_is_ready():self.reply.setText('服务未就绪');return
        request=Trigger.Request() if name=='reset' else SetBool.Request(data=value)
        self.pending.append(client.call_async(request))
    def tick(self):
        if not rclpy.ok():self.timer.stop();QtWidgets.QApplication.instance().quit();return
        rclpy.spin_once(self.node,timeout_sec=0)
        for future in self.pending[:]:
            if future.done():
                self.pending.remove(future)
                try:r=future.result();self.reply.setText(('✓ ' if r.success else '未执行：')+r.message)
                except Exception as exc:self.reply.setText(str(exc))
        state=self.state;fresh=time.monotonic()-self.received<.5;mode=state.get('robot_mode','DISCONNECTED') if fresh else 'DISCONNECTED'
        grips=state.get('grips',{})
        self.summary.setText(f'{"模拟器" if state.get("simulation") else "S600 真机"} · {mode}\n头显：{"已连接" if fresh and state.get("connected") else "等待连接"} · 已收 {state.get("frames",0)} 帧\n左握持：{"按住" if grips.get("left") else "松开"}　右握持：{"按住" if grips.get("right") else "松开"}\nPinocchio 逆解 {state.get("ik_ms",0):.1f} ms · 场景检查 {state.get("check_ms",0):.1f} ms')
        self.message.setText(state.get('message',''))
        self.arm.setEnabled(fresh and mode=='DISABLED' and not self.pending)
        self.start.setEnabled(fresh and state.get('ready',False) and not self.pending)
        self.pause.setEnabled(fresh and mode=='VR');self.disable.setEnabled(fresh and mode in ('ARMING','HOLD','EXECUTING','VR','FAULT'))
        self.reset.setEnabled(fresh and mode=='FAULT' and not self.pending)


def main():
    rclpy.init();node=rclpy.create_node('openarm_vr_panel');app=QtWidgets.QApplication(sys.argv)
    font=app.font();font.setPointSize(11);app.setFont(font);app.setStyle('Fusion')
    app.setStyleSheet((Path(__file__).resolve().parents[1]/'openarm_live_pc/dark.qss').read_text())
    window=Panel(node);window.show();app.aboutToQuit.connect(window.timer.stop);code=app.exec_()
    node.destroy_node()
    if rclpy.ok():rclpy.shutdown()
    return code


if __name__=='__main__':sys.exit(main())
