import zmq
import json
import threading

class IPCChannel:
    def __init__(self, context=None):
        self.context = context or zmq.Context()

    def create_publisher(self, port=5555):
        socket = self.context.socket(zmq.PUB)
        socket.bind(f"tcp://*:{port}")
        return socket

    def create_subscriber(self, port=5555, topic_filter=""):
        socket = self.context.socket(zmq.SUB)
        socket.connect(f"tcp://localhost:{port}")
        socket.setsockopt_string(zmq.SUBSCRIBE, topic_filter)
        return socket

    def create_push(self, port=5560):
        socket = self.context.socket(zmq.PUSH)
        socket.bind(f"tcp://*:{port}")
        return socket

    def create_pull(self, port=5560):
        socket = self.context.socket(zmq.PULL)
        socket.connect(f"tcp://localhost:{port}")
        return socket

    @staticmethod
    def send_json(socket, topic, data):
        message = f"{topic} {json.dumps(data)}"
        socket.send_string(message)

    @staticmethod
    def receive_json(socket, flags=0):
        try:
            message = socket.recv_string(flags)
            topic, json_data = message.split(" ", 1)
            return topic, json.loads(json_data)
        except zmq.Again:
            raise
        except Exception as e:
            print(f"[IPC ERROR] {e}")
            return None, None
