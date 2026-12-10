#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from unitree_go.msg import Go2FrontVideoData
import gi
import cv2
import numpy as np
import threading
import queue

gi.require_version('Gst', '1.0')
from gi.repository import Gst, GLib

class Go2H264Viewer(Node):
    def __init__(self):
        super().__init__('go2_h264_viewer')
        
        # Cola para desacoplar el callback de ROS del pipeline de GStreamer
        self.frame_queue = queue.Queue(maxsize=30)
        
        # Inicializar GStreamer
        Gst.init(None)
        self.pipeline = None
        self.appsrc = None
        self.appsink = None
        self._build_pipeline()
        
        # Suscriptor al topic de video
        self.subscription = self.create_subscription(
            Go2FrontVideoData,
            '/frontvideostream',
            self.listener_callback,
            10  # QoS depth
        )
        
        # Hilo dedicado a extraer frames del appsink y mostrarlos
        self.running = True
        self.display_thread = threading.Thread(target=self.display_loop)
        self.display_thread.start()
        
        self.get_logger().info('Nodo Go2 H264 Viewer iniciado')

    def _build_pipeline(self):
        """Crea el pipeline de GStreamer: appsrc -> h264parse -> avdec_h264 -> videoconvert -> appsink"""
        pipeline_str = (
            'appsrc name=ros_source is-live=true block=true format=time '
            '! video/x-h264, stream-format=byte-stream, alignment=au '
            '! h264parse '
            '! avdec_h264 '
            '! videoconvert '
            '! video/x-raw, format=BGR '
            '! appsink name=ros_sink emit-signals=true sync=false max-buffers=2 drop=true'
        )
        try:
            self.pipeline = Gst.parse_launch(pipeline_str)
            self.appsrc = self.pipeline.get_by_name('ros_source')
            self.appsink = self.pipeline.get_by_name('ros_sink')
            
            # Conectar la señal 'new-sample' del appsink para extraer frames
            self.appsink.connect('new-sample', self._on_new_sample)
            
            self.pipeline.set_state(Gst.State.PLAYING)
            self.get_logger().info('Pipeline de GStreamer iniciado')
        except Exception as e:
            self.get_logger().error(f'Error al crear el pipeline: {e}')
            raise

    def _on_new_sample(self, sink):
        """Callback cuando hay un nuevo frame decodificado en el appsink."""
        sample = sink.emit('pull-sample')
        if sample is None:
            return Gst.FlowReturn.ERROR
        
        buf = sample.get_buffer()
        caps = sample.get_caps()
        structure = caps.get_structure(0)
        width = structure.get_value('width')
        height = structure.get_value('height')
        
        # Extraer los datos del buffer como un array de NumPy
        success, map_info = buf.map(Gst.MapFlags.READ)
        if not success:
            return Gst.FlowReturn.ERROR
        
        try:
            frame = np.ndarray(
                (height, width, 3),
                buffer=map_info.data,
                dtype=np.uint8
            ).copy()  # Copia porque el buffer se libera al desmapear
        finally:
            buf.unmap(map_info)
        
        # Poner el frame en la cola (descartar si está llena para no bloquear)
        try:
            self.frame_queue.put_nowait(frame)
        except queue.Full:
            pass  # Frame descartado, es aceptable para visualización en vivo
        
        return Gst.FlowReturn.OK

    def listener_callback(self, msg: Go2FrontVideoData):
        """Recibe fragmentos H.264 y los inyecta en appsrc."""
        if not msg.video720p:
            return
        
        data = bytes(msg.video720p)
        
        # Crear un buffer de GStreamer y empujarlo a appsrc
        buf = Gst.Buffer.new_wrapped(data)
        ret = self.appsrc.emit('push-buffer', buf)
        
        if ret != Gst.FlowReturn.OK:
            self.get_logger().warn(f'push-buffer falló: {ret}')

    def display_loop(self):
        """Hilo que extrae frames de la cola y los muestra con OpenCV."""
        while self.running and rclpy.ok():
            try:
                frame = self.frame_queue.get(timeout=0.1)
            except queue.Empty:
                continue
            
            cv2.imshow('Go2 Front Camera (H.264 720p)', frame)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                self.running = False
                break

    def destroy_node(self):
        """Limpieza ordenada al cerrar."""
        self.running = False
        if self.display_thread.is_alive():
            self.display_thread.join(timeout=1.0)
        
        if self.pipeline:
            self.pipeline.set_state(Gst.State.NULL)
        
        cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Go2H264Viewer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
