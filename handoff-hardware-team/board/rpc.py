import json, socket, sys
def call(method, params, sock="/tmp/robotd.sock"):
    s = socket.socket(socket.AF_UNIX); s.connect(sock); s.settimeout(5)
    s.sendall((json.dumps({"jsonrpc": "2.0", "id": 1, "method": method, "params": params}) + "\n").encode())
    buf = b""
    while True:
        buf += s.recv(65536)
        for line in buf.split(b"\n"):
            if line.strip():
                m = json.loads(line)
                if m.get("id") == 1:
                    return m
if __name__ == "__main__":
    print(call(sys.argv[1], json.loads(sys.argv[2]), *sys.argv[3:]))
