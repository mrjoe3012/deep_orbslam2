import zmq

def main():
    context = zmq.Context()

    socket = context.socket(zmq.REP)
    socket.bind("ipc://cheese")

    print("Server listening on ipc://orbslam2_socket")

    while True:
        msg = socket.recv_string()
        print("Received:", msg)

        socket.send_string("hello from server")

if __name__ == "__main__":
    main()
