import socket
import threading
import asyncio
import websockets

# ================= CẤU HÌNH SERVER =================
MQTT_PORT = 1883   # Cổng dành cho ESP32
WS_PORT = 8080     # Cổng dành cho Web Dashboard

tcp_clients = []
ws_clients = set()
ws_loop = None

# ================= ĐÓNG GÓI LỆNH MQTT (GỬI XUỐNG ESP32) =================
def build_mqtt_publish(topic, payload):
    """Đóng gói dữ liệu thành chuẩn MQTT Publish để ESP32 đọc được"""
    topic_bytes = topic.encode('utf-8')
    payload_bytes = payload.encode('utf-8')
    rem_len = 2 + len(topic_bytes) + len(payload_bytes)

    packet = bytearray([0x30, rem_len]) # 0x30 là mã lệnh Publish
    packet.append(len(topic_bytes) >> 8)
    packet.append(len(topic_bytes) & 0xFF)
    packet.extend(topic_bytes)
    packet.extend(payload_bytes)
    return bytes(packet)

# ================= WEBSOCKET SERVER (NHẬN LỆNH TỪ WEB) =================
async def ws_handler(websocket):
    ws_clients.add(websocket)
    print("🌐 [WEB] Trình duyệt đã kết nối Dashboard!")
    try:
        async for message in websocket:
            print(f"📥 [WEB] Nút bấm phát lệnh: {message}")
            
            # Gửi lệnh DỪNG (1) hoặc CHẠY (0) xuống cho tất cả ESP32
            mqtt_packet = build_mqtt_publish("robot/car1/command", message)
            for c in tcp_clients:
                try:
                    c.send(mqtt_packet)
                except:
                    pass
    except websockets.exceptions.ConnectionClosed:
        pass
    finally:
        ws_clients.remove(websocket)
        print("🌐 [WEB] Trình duyệt đã ngắt kết nối.")

# [ĐÃ SỬA] Bao bọc server trong một hàm async chuẩn của Python 3.13
async def main_ws():
    async with websockets.serve(ws_handler, "0.0.0.0", WS_PORT):
        await asyncio.Future() # Giữ luồng chạy vô tận

def start_ws_server():
    global ws_loop
    ws_loop = asyncio.new_event_loop()
    asyncio.set_event_loop(ws_loop)
    # [ĐÃ SỬA] Chạy event loop một cách an toàn
    ws_loop.run_until_complete(main_ws())

# ================= MQTT BROKER (NHẬN DỮ LIỆU TỪ ESP32) =================
def parse_mqtt_connect(data):
    if len(data) >= 2 and data[0] == 0x10:
        return bytes([0x20, 0x02, 0x00, 0x00])
    return None

def handle_tcp_client(client_socket, addr):
    print(f"🔌 [ESP32] Đã kết nối từ: {addr}")
    tcp_clients.append(client_socket)
    is_first = True

    while True:
        try:
            data = client_socket.recv(4096)
            if not data: break
            # Phản hồi tín hiệu nhịp tim (PINGREQ) cho ESP32 để giữ kết nối không bị đứt
            if data[0] == 0xC0:
                client_socket.send(bytes([0xD0, 0x00]))
                continue
            if is_first:
                connack = parse_mqtt_connect(data)
                if connack:
                    client_socket.send(connack)
                    is_first = False
                    continue

            # Bóc tách gói tin MQTT do ESP32 gửi
            if len(data) > 2 and (data[0] & 0xF0) == 0x30:
                topic_len = (data[2] << 8) | data[3]
                payload_idx = 4 + topic_len
                
                if len(data) > payload_idx:
                    payload_char = chr(data[payload_idx])
                    
                    # Chỉ lấy trạng thái 0 (Thẳng), 1 (Trái), 2 (Phải) và đẩy thẳng lên Web
                    if payload_char in ['0', '1', '2']:
                        # [ĐÃ SỬA] Kiểm tra loop is_running và dùng list() để tránh lỗi bộ nhớ
                        if ws_loop is not None and ws_loop.is_running():
                            for ws in list(ws_clients): 
                                asyncio.run_coroutine_threadsafe(ws.send(payload_char), ws_loop)
        except:
            break

    if client_socket in tcp_clients:
        tcp_clients.remove(client_socket)
    client_socket.close()

def start_tcp_server():
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(("0.0.0.0", MQTT_PORT))
    server.listen(10)
    
    while True:
        client, addr = server.accept()
        threading.Thread(target=handle_tcp_client, args=(client, addr), daemon=True).start()

# ================= CHẠY SERVER =================
if __name__ == "__main__":
    print("=========================================================")
    print(f"🚀 SERVER STREAM TRỰC TIẾP ĐÃ KHỞI ĐỘNG!")
    
    threading.Thread(target=start_ws_server, daemon=True).start()
    print(f"🌐 WebSocket lắng nghe Web tại cổng: {WS_PORT}")
    
    print(f"🔌 MQTT Broker lắng nghe ESP32 tại cổng: {MQTT_PORT}")
    print("=========================================================")
    
    start_tcp_server()