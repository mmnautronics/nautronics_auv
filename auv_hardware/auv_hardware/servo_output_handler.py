from sensor_msgs.msg import JointState


class ServoOutputHandler:
    """ArduSub'in sekiz iticiye gonderdigi gercek PWM (SERVO_OUTPUT_RAW).

    /pwm_router'dan farkli: o ArduSub'a giden kumanda kanallaridir, bu ise
    ArduSub'in karistirma sonrasi motorlara yazdigi degerdir. JointState yalnizca
    zaman damgali bir dizi olarak kullaniliyor: position = PWM [us].
    """

    def __init__(self, node, publisher):
        self.node = node
        self.publisher = publisher
        self.names = [f'thruster{i}' for i in range(1, 9)]

    def handle_message(self, msg):
        if msg.port != 0:       # 0 = ana cikislar (1-8)
            return
        out = JointState()
        out.header.stamp = self.node.get_clock().now().to_msg()
        out.name = self.names
        out.position = [float(getattr(msg, f'servo{i}_raw')) for i in range(1, 9)]
        self.publisher.publish(out)
