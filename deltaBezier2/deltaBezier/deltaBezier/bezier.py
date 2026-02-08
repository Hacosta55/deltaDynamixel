import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from geometry_msgs.msg import Vector3

import numpy as np
import math
import cv2
import urllib.request

from deltaBezier import cinem

url = "http://192.168.1.82/foto"#"http://10.0.0.8/foto"


class bezier(Node):

    def __init__(self):
        super().__init__("interpolacion_bezier")

        # ---------------- CONFIG ----------------
        self.z = 20
        self.numP = 3

        # ---------------- ESTADO ----------------
        self.valor1 = 0
        self.valor2 = 0
        self.cnt = 1
        self.banderaPuntos = False
        self.banderaEstados = 0

        # ---------------- ARREGLOS ----------------
        self.puntos_x = np.zeros(self.numP)
        self.puntos_y = np.zeros(self.numP)

        self.Tt = np.zeros((self.numP, self.numP))
        self.T = np.zeros((self.numP, self.numP))
        self.TtT2 = np.zeros((self.numP, self.numP))

        # ---------------- ROS ----------------
        self.subscribe_joy = self.create_subscription(
            Joy, "/joy", self.recibe_joy, 10
        )
        self.publicaPunto = self.create_publisher(
            Vector3, "/vector3", 10
        )

        # ---------------- BEZIER ----------------
        self.T, self.Tt = self.valoresT()
        self.m2 = self.matBase()
        self.m = np.linalg.inv(self.m2)
        self.TtT1 = np.dot(self.Tt, self.T)

        # matriz precalculada
        self.TtT2[:] = [
            [1.00079904, -2.99640431,  1.997602876],
            [-2.99640431, 25.96883739, -23.97123452],
            [1.997602876, -23.97123452, 23.97123452]
        ]

        self.inicio = np.dot(self.TtT2, self.Tt)
        self.final = np.dot(self.m, self.inicio)

        # ---------------- TIMER ----------------
        self.timer = self.create_timer(1.0, self.interp)

        self.get_logger().info("Nodo Bezier iniciado")

    # ==========================================================
    # JOYSTICK
    # ==========================================================
    def recibe_joy(self, msg):
        x = msg.axes[0] * 100
        y = msg.axes[1] * 100

        if x == 0.0 and y == 0.0:
            return

        xCirc, yCirc, circ = self.foto()

        if circ is None and self.cnt < self.numP:
            if x != self.valor1 or y != self.valor2:

                #if self.cnt == 1:
                #    self.puntos_x[0] = x
                #    self.puntos_y[0] = y

                self.puntos_x[self.cnt-1] = x
                self.puntos_y[self.cnt-1] = y

                self.valor1 = x
                self.valor2 = y
                self.cnt += 1
        elif circ is not None and self.cnt<self.numP:
            if x != self.valor1 or y != self.valor2:

                #if self.cnt == 1:
                #    self.puntos_x[0] = x
                #    self.puntos_y[0] = y

                #self.puntos_x[self.cnt-1] = xCirc
                #self.puntos_y[self.cnt-1] = yCirc
                
                
                xCirc2,_,_=self.foto() 
                if xCirc2 is not None and xCirc!=xCirc2:
                    #el ultimo punto a interpolar debe ser el objetivo
                    self.puntos_x[2] = xCirc#el centroide de la imagen debe estar en mm no en pixeles
                    self.puntos_y[2] = yCirc
                    xi=xCirc
                    xd=xCirc2
                    focal=0.32 
                    #focal=0#depende de pruebas, una calibracion previa 
                    disparidad=abs(xi-xd)#distancia en pixeles #depende de la trayectoria que ponga 
                    #((x2-x1)**2 + (y2-y1)**2)**0.5=2.5cm #para el circulo de r=20cm 
                    baseline=((x-self.valor1)**2 + (y-self.valor2)**2)**0.5#distancia entre camaras dada en la misma unidad de x,y,z 
                    #esp 32 cam tiene lente con distancia focal de 3.2mm
                    self.z=(focal*baseline)/disparidad 
                    
                    print("focal: "+ self.z)                
                    #self.valor1 = xCirc
                    #self.valor2 = yCirc
                    self.cnt = 2
                
        self.banderaPuntos=True
        # -------- CUANDO YA HAY 3 PUNTOS --------
        #if self.cnt == self.numP and not self.banderaPuntos:
        #    self.coordX, self.coordY, self.coordCx, self.coordCy = self.curvaBezier()
        #    self.banderaPuntos = True
        #    self.banderaEstados = 1
        #    self.get_logger().info("Bezier calculado, iniciando secuencia")

    # ==========================================================
    # CAMARA
    # ==========================================================
    def foto(self):
        try:
            req = urllib.request.urlopen(url, timeout=1)
            arr = np.asarray(bytearray(req.read()), dtype=np.uint8)
            img = cv2.imdecode(arr, -1)
        except:
            return None, None, None

        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        gray = cv2.medianBlur(gray, 5)

        circles = cv2.HoughCircles(
            gray,
            cv2.HOUGH_GRADIENT,
            dp=1,
            minDist=100,
            param1=100,
            param2=40,
            minRadius=10,
            maxRadius=90
        )

        if circles is not None:
            circles = np.uint16(np.around(circles))
            x, y, r = circles[0][0]
            return x, y, r
        elif r is None: 
            return None, None, None

    # ==========================================================
    # BEZIER
    # ==========================================================
    def valoresT(self):
        for i in range(self.numP):
            self.T[0][i] = i / (self.numP - 1)

        for j in range(self.numP):
            for l in range(self.numP):
                self.Tt[j][l] = self.T[0][l] ** j

        self.T = self.Tt.transpose()
        return self.T, self.Tt

    def curvaBezier(self):
        self.X = self.puntos_x.copy()
        self.Y = self.puntos_y.copy()

        self.cx = np.matmul(self.final, self.X)
        self.cy = np.matmul(self.final, self.Y)

        self.get_logger().info(
            f"Puntos Bezier: "
            f"({self.cx[0]}, {self.cy[0]}) -> "
            f"({self.cx[1]}, {self.cy[1]}) -> "
            f"({self.cx[2]}, {self.cy[2]})"
        )

        return self.X, self.Y, self.cx, self.cy

    # ==========================================================
    # IK + PUBLICACION
    # ==========================================================
    def interp(self):

        #if not hasattr(self, "coordCx"):
        #    return

        #if np.all(self.coordCx == 0) and np.all(self.coordCy == 0):
        #    self.get_logger().warn("Bezier zero — skipping")
        #    return

        motores = Vector3()

        #motores.x, motores.y, motores.z, erro = cInv2.DeltaIK(
        #    10.0, 7.0, 9.5, 24.0,
        #    0, 2 * math.pi / 3, -2 * math.pi / 3,
        #    self.coordCx[estado - 1],
        #    self.coordCy[estado - 1],
        #    self.z,
        #    0.0
        #)
        motores.x,motores.y,motores.z=cinem.ik([self.valor1,self.valor2,self.z])#[self.coordCx[estado - 1],self.coordCy[estado - 1],
                                                #self.z])

        #if motores.x == None:
        #    self.get_logger().warn(f"IK error at state {estado}")
        #    return

        #motores.x = math.degrees(motores.x)
        #motores.y = math.degrees(motores.y)
        #motores.z = math.degrees(motores.z)

        self.publicaPunto.publish(motores)
        self.valor1 = 0
        self.valor2 = 0
        self.cnt = 1
        self.banderaPuntos=False
    # ==========================================================
    # SECUENCIA TEMPORAL (1 Hz)
    # ==========================================================
    #def secuencia(self):

    #    if not self.banderaPuntos:
    #        return

    #    if self.banderaEstados == 1:
    #        self.interp(1)
    #        self.banderaEstados = 2

    #    elif self.banderaEstados == 2:
    #        self.interp(2)
    #        self.banderaEstados = 3

    #    elif self.banderaEstados == 3:
    #        self.interp(3)
    #        self.banderaEstados = 0

    #    elif self.banderaEstados == 0:
    #        self.banderaPuntos = False
    #        self.valor1 = 0
    #        self.valor2 = 0
    #        self.cnt = 1
    #        self.puntos_x[:] = 0.0
    #        self.puntos_y[:] = 0.0


    # ==========================================================
    # MATRIZ BASE
    # ==========================================================
    def matBase(self):
        M = np.zeros((self.numP, self.numP))

        for i in range(self.numP):
            M[i, i] = math.comb(self.numP - 1, i)

        for c in range(self.numP):
            for r in range(self.numP):
                signo = 1 if (r + 2 * c) % 2 == 0 else -1
                #M[r, c] = signo * math.comb(r, c) * M[r, r]
                if r >= c:
                    M[r, c] = signo * math.comb(r, c) * M[r, r]
                else:
                    M[r, c] = 0.0

        return M


# ==========================================================
# MAIN
# ==========================================================
def main(args=None):
    rclpy.init(args=args)
    nodo = bezier()
    rclpy.spin(nodo)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
