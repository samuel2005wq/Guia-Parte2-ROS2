import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from turtlesim.msg import Pose
from example_interfaces.srv import AddTwoInts  # Servicio simple para cambiar el modo (campo 'a' usado)
import math


class TurtleController(Node):
    """
    Nodo controlador para la tortuga de turtlesim.

    Funcionalidad:
    - Publica velocidades en `/turtle1/cmd_vel`.
    - Se suscribe a `/turtle1/pose` para conocer la posición actual.
    - Expone un servicio `set_mode` (tipo AddTwoInts) para cambiar entre modos:
        0 -> Manual (no publica para permitir teleop)
        1 -> Círculos constantes
        2 -> Seguir una trayectoria de 3 puntos
    """

    def __init__(self):
        # Inicializa el nodo con un nombre legible
        super().__init__('turtle_controller_node')

        # Publisher: comando de velocidad (linear + angular)
        # Cola de 10 mensajes (QoS simple para ejemplo)
        self.cmd_pub = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)

        # Subscriber: recibe la pose actual de la tortuga
        # callback `pose_callback` actualiza `self.current_pose`
        self.pose_sub = self.create_subscription(Pose, '/turtle1/pose', self.pose_callback, 10)

        # Servicio para cambiar modo usando el tipo AddTwoInts
        # Se usa el campo `a` de la petición para pasar el modo
        self.mode_service = self.create_service(AddTwoInts, 'set_mode', self.set_mode_callback)

        # Timer de control que llama a `control_loop` a 10 Hz
        self.timer = self.create_timer(0.1, self.control_loop)

        # Estado interno del controlador
        self.current_mode = 0       # Modo inicial: 0 (manual)
        self.current_pose = None    # Se llenará desde `pose_callback`

        # Puntos de la trayectoria para el modo 2
        # Cada punto es una tupla (x, y) en el espacio de turtlesim
        self.puntos = [(2.0, 2.0), (8.0, 2.0), (5.0, 8.0)]
        self.indice_punto = 0       # Índice del punto objetivo actual

        self.get_logger().info("Nodo controlador iniciado en MODO 0 (MANUAL)")

    def set_mode_callback(self, request, response):
        """
        Callback del servicio `set_mode`.

        Usa `request.a` para recibir el modo deseado (0, 1 o 2).
        Rellena `response.sum` con el modo aceptado o -1 en caso de error
        (debido a que AddTwoInts obliga un campo de respuesta llamado `sum`).
        """

        # Validamos que el modo esté entre las opciones disponibles
        if request.a in [0, 1, 2]:
            self.current_mode = request.a

            # Si cambiamos al modo 2 (trayectoria), reiniciamos el índice
            if self.current_mode == 2:
                self.indice_punto = 0
                self.get_logger().info("Reiniciando trayectoria desde el primer punto")

            # Usamos el campo `sum` para devolver el modo actual como confirmación
            response.sum = self.current_mode
            self.get_logger().info(f"Cambiando a Modo {self.current_mode}")
        else:
            # Modo inválido: registramos error y devolvemos -1
            self.get_logger().error("Modo inválido. Usa 0 (Manual), 1 (Círculo) o 2 (Trayectoria)")
            response.sum = -1

        return response

    def pose_callback(self, msg):
        """
        Callback del subscriber de pose.

        Guarda la última pose recibida para que el lazo de control la use.
        """

        self.current_pose = msg

    def control_loop(self):
        """
        Lazo de control invocado periódicamente por el timer.

        Comportamiento por modos:
        - 0 (Manual): no publica comandos para permitir control por teleop.
        - 1 (Círculos): publica velocidades constantes para describir círculos.
        - 2 (Trayectoria): navega por los puntos definidos en `self.puntos`.
        """

        # Creamos un mensaje Twist vacío que podemos modificar según el modo
        cmd = Twist()

        # MODO 0: Manual
        if self.current_mode == 0:
            # No publicamos nada aquí para que una herramienta de teleoperación
            # pueda publicar comandos de velocidad sin interferencias.
            pass

        # MODO 1: Círculos
        elif self.current_mode == 1:
            # Velocidad lineal constante hacia adelante y rotación constante
            cmd.linear.x = 2.0
            cmd.angular.z = 1.0
            self.cmd_pub.publish(cmd)

        # MODO 2: Trayectoria mediante control proporcional simple
        elif self.current_mode == 2:
            # Si aún quedan puntos por alcanzar
            if self.indice_punto < len(self.puntos):
                target_x, target_y = self.puntos[self.indice_punto]

                # Protegemos el cálculo si no hemos recibido todavía la pose
                if self.current_pose is None:
                    # Aún no conocemos la posición; esperamos a recibirla
                    self.get_logger().warning("Esperando pose antes de controlar trayectoria")
                    return

                # Cálculo de vector hacia el punto objetivo
                dx = target_x - self.current_pose.x
                dy = target_y - self.current_pose.y
                distancia = math.sqrt(dx**2 + dy**2)

                # Si estamos suficientemente cerca del punto, avanzamos al siguiente
                if distancia < 0.1:
                    self.get_logger().info(f"Punto {self.indice_punto + 1} alcanzado")
                    self.indice_punto += 1
                else:
                    # Dirección deseada expresada como ángulo
                    angulo_deseado = math.atan2(dy, dx)

                    # Error de orientación: cuánto debemos girar
                    error_angulo = angulo_deseado - self.current_pose.theta

                    # Normalizamos el error de ángulo al rango [-pi, pi]
                    error_angulo = math.atan2(math.sin(error_angulo), math.cos(error_angulo))

                    # Control proporcional simple:
                    # - velocidad lineal proporcional a la distancia
                    # - velocidad angular proporcional al error de ángulo
                    cmd.linear.x = 1.5 * distancia
                    cmd.angular.z = 5.0 * error_angulo
                    self.cmd_pub.publish(cmd)
            else:
                # Si ya no quedan puntos, volvemos a modo manual
                self.get_logger().info("Trayectoria completada. Volviendo a MANUAL")
                self.current_mode = 0


def main(args=None):
    # Inicializa RCLPY y ejecuta el nodo hasta interrupción
    rclpy.init(args=args)
    node = TurtleController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        # Permitir finalizar con Ctrl+C sin mostrar traza larga
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()