import sys
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy

from PyQt5 import QtCore, uic
from PyQt5.QtWidgets import QWidget, QApplication

from ament_index_python.packages import get_package_share_directory
from bezierGUI.joystickView import JoystickView
import os


class VirtualJoyWidget(QWidget):

    def __init__(self, node):
        super().__init__()
        self.bandera=0
        self.t = 0.0
        self.periodo = 20.0  

  
        ui_file = "/home/delta/bezierGUI/bezierGUI/VirtualJoy.ui"
        
        FormClass, _ = uic.loadUiType(ui_file)
        self.ui = FormClass()
        self.ui.setupUi(self)

  
        self.node = node
        self.pub = None


        self.joy = self.findChild(JoystickView, "joy")

        self.ui.topicLineEdit.setText("BIENVENIDO USUARIO¡¡¡¡")
        self.ui.rateSpinBox.setValue(1)


        self.ui.topicLineEdit.returnPressed.connect(self.updatePublisher)
        self.ui.publishCheckBox.stateChanged.connect(self.updateTimer)
        self.ui.rateSpinBox.valueChanged.connect(self.updateTimer)

        self.joy.xMoved.connect(self.updateJoyPosLabel)
        self.joy.yMoved.connect(self.updateJoyPosLabel)


        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self.publishJoyMessage)


        self.updatePublisher()
        self.updateTimer()
        self.joy.setMode("circle")


    def updatePublisher(self):
        topic ="/joy"

        if self.pub:
            self.node.get_logger().info(
                f"Unregistering old publisher on {self.pub.topic_name}"
            )

        self.pub = self.node.create_publisher(Joy, topic, 10)
        self.node.get_logger().info(f"Publishing to {topic}")


    def updateTimer(self):
        if self.ui.publishCheckBox.isChecked() or not self.ui.publishCheckBox.isChecked():
            rate = self.ui.rateSpinBox.value()
            self.timer.start(int(1000 / rate))
        else:
            self.timer.stop()

    def publishJoyMessage(self):
        msg = Joy()

        if self.ui.publishCheckBox.isChecked():
            # Trayectoria
            msg.axes = self.caminos()
            self.updateTime()
        else:
            # Joystick manual
            joy_val = self.joy.getJoyValue()
            msg.axes = [joy_val['x'], joy_val['y']]

        msg.header.stamp = self.node.get_clock().now().to_msg()
        self.pub.publish(msg)
        #self.node.get_logger().info(f"Enviado Joy: axes={msg.axes}")
    def caminos(self):
        r = 0.12
        w = 2 * math.pi / self.periodo
        if self.bandera==0:
            x = r * math.cos(w * self.t)
            y = r * math.sin(w * self.t)
        else:
            T = self.periodo / 4
            s = (self.t % T) / T
            if self.t < T:
                x = -0.12 + 0.24*s
                y = -0.12
            elif self.t < 2*T:
                x = 0.12
                y = -0.12 + 0.24*s
            elif self.t < 3*T:
                x = 0.12 - 0.24*s
                y = 0.12
            else:
                x = -0.12
                y = 0.12 - 0.24*s
                self.bandera=0
        return [x, y]

    def updateTime(self):
        dt = self.ui.rateSpinBox.value()
        self.t += dt
        if self.t > self.periodo:
            self.t = 0.0
            self.bandera=0

    def updateJoyPosLabel(self):
        joy = self.joy.getJoyValue()
        self.ui.joyPosLabel.setText(
            f"({joy['x']:.2f}, {joy['y']:.2f})"
        )



def main(args=None):
    rclpy.init(args=args)

    app = QApplication(sys.argv)
    node = rclpy.create_node('virtual_joy_node')

    widget = VirtualJoyWidget(node)
    widget.setWindowTitle("GUI DELTA TELEOPERADO")
    widget.show()

    ros_timer = QtCore.QTimer()
    ros_timer.timeout.connect(lambda: rclpy.spin_once(node, timeout_sec=0))
    ros_timer.start(10)

    app.exec_()

    node.destroy_node()
    rclpy.shutdown()



