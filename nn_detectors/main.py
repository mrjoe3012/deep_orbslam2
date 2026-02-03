from server import Server
from argparse import ArgumentParser
import sys
import torch

def main():
    parser = ArgumentParser()
    parser.add_argument('socket_pathname')
    if not torch.cuda.is_available():
        print("CUDA is not available! Models will run on the CPU.")
    args = parser.parse_args()
    pathname = args.socket_pathname

    server = Server(socket_name=pathname)
    server.run()

if __name__ == "__main__":
    main()
