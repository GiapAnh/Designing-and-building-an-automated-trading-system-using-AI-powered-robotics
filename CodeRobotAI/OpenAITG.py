import socket
import os
import base64
import mimetypes

from openai import OpenAI


# ============================================================
# CONFIG
# ============================================================

SERVER_IP = "0.0.0.0"
SERVER_PORT = 10000

OPENAI_MODEL = "gpt-5.6-luna"
AI_TIMEOUT_SECONDS = 30

IMAGE_FOLDER = "received_images"
MAX_IMAGE_SIZE = 2_000_000


BASE_DIR = os.path.dirname(os.path.abspath(__file__))
REFERENCE_IMAGE_FOLDER = os.path.join(
    BASE_DIR,
    "reference_images"
)

REFERENCE_A_IMAGE = None
REFERENCE_B_IMAGE = None

PHASE_OUTBOUND = "OUTBOUND"
PHASE_RETURN = "RETURN"
PHASE_DONE = "DONE"

delivery_phase = PHASE_OUTBOUND
command_sequence = 0

os.makedirs(
    os.path.join(BASE_DIR, IMAGE_FOLDER),
    exist_ok=True
)


# ============================================================
# OPENAI CLIENT
# ============================================================

client = OpenAI()


# ============================================================
# VALID COMMAND
# ============================================================

VALID_COMMANDS = {
    "FORWARD",
    "BACKWARD",
    "LEFT",
    "RIGHT",
    "STOP"
}


def validate_command(command):

    command = command.strip().upper()

    if command in VALID_COMMANDS:
        return command

    for valid_command in [
        "FORWARD",
        "BACKWARD",
        "LEFT",
        "RIGHT",
        "STOP"
    ]:
        if valid_command in command:
            return valid_command

    print("WARNING: AI returned invalid command.")
    print("Fallback -> STOP")

    return "STOP"


# ============================================================
# REFERENCE IMAGE HELPERS
# ============================================================

def find_reference_image(label):
    """
    Tìm ảnh A/B trong reference_images.

    Ưu tiên:
        A.jpg / B.jpg
        A.jpeg / B.jpeg
        A.png / B.png

    Đường dẫn được tính từ vị trí file Python, không phụ thuộc
    vào thư mục mà người dùng đang đứng khi chạy Python.
    """

    candidates = [
        f"{label}.jpg",
        f"{label}.jpeg",
        f"{label}.png",
        f"{label}.JPG",
        f"{label}.JPEG",
        f"{label}.PNG"
    ]

    for filename in candidates:
        path = os.path.join(
            REFERENCE_IMAGE_FOLDER,
            filename
        )

        if os.path.isfile(path):
            return path

    return None


def get_mime_type(path):
    """Xác định MIME type của ảnh tham chiếu."""

    mime_type, _ = mimetypes.guess_type(path)

    if mime_type in {
        "image/jpeg",
        "image/png",
        "image/webp"
    }:
        return mime_type

    return "image/jpeg"


def load_reference_image(path):
    """
    Đọc ảnh tham chiếu và chuyển thành Data URI.
    """

    if path is None:
        return None

    if not os.path.isfile(path):
        return None

    with open(path, "rb") as image_file:
        image_data = image_file.read()

    if len(image_data) == 0:
        return None

    encoded = base64.b64encode(
        image_data
    ).decode("utf-8")

    mime_type = get_mime_type(path)

    return f"data:{mime_type};base64,{encoded}"


def load_reference_paths():
    """Tìm và cập nhật đường dẫn ảnh A/B."""

    global REFERENCE_A_IMAGE
    global REFERENCE_B_IMAGE

    REFERENCE_A_IMAGE = find_reference_image("A")
    REFERENCE_B_IMAGE = find_reference_image("B")


def print_reference_status():
    """In trạng thái ảnh tham chiếu để dễ kiểm tra lỗi NONE."""

    print()
    print("========== REFERENCE IMAGES ==========")
    print("Reference folder:")
    print(REFERENCE_IMAGE_FOLDER)

    if REFERENCE_A_IMAGE is not None:
        print("A reference: OK")
        print("A file:", REFERENCE_A_IMAGE)
    else:
        print("A reference: NOT FOUND")
        print("Expected: A.jpg / A.jpeg / A.png")

    if REFERENCE_B_IMAGE is not None:
        print("B reference: OK")
        print("B file:", REFERENCE_B_IMAGE)
    else:
        print("B reference: NOT FOUND")
        print("Expected: B.jpg / B.jpeg / B.png")

    print("=====================================")
    print()


# ============================================================
# DELIVERY / TARGET PROMPT
# ============================================================

def build_phase_instruction():

    if delivery_phase == PHASE_OUTBOUND:
        target = "B"
        other = "A"
        phase = "A đến B"

    elif delivery_phase == PHASE_RETURN:
        target = "A"
        other = "B"
        phase = "B về A"

    else:
        target = "NONE"
        other = "NONE"
        phase = "đã hoàn thành"

    reference_description = (
        "ĐIỂM B - ẢNH THAM CHIẾU B: "
        "một bình nước màu đen, thân hình trụ, có nắp trên màu bạc kim loại "
        "phản chiếu, vòng trắng ở phần cổ nắp, phần thân có nhãn màu trắng, "
        "trên nhãn có vùng đỏ hình tròn ghi SUS 316 và chữ thương hiệu màu tối. "
        "Đây là vật thể nhận dạng chính của B. "
        "Khi ảnh bị mờ, hãy ưu tiên hình dáng chai trụ màu đen, nắp kim loại bạc, "
        "vòng trắng và vùng nhãn đỏ/trắng thay vì yêu cầu đọc chính xác toàn bộ chữ. "
        "Các chi tiết chữ có thể bị mờ nhưng hình dạng tổng thể vẫn có giá trị. "
        "\n\n"
        "ĐIỂM A - ẢNH THAM CHIẾU A: "
        "một hộp giấy hình chữ nhật cao, thân hộp màu trắng, dạng hộp đóng gói. "
        "Mặt trước/cạnh hộp có chữ màu tím đậm, nổi bật với dòng MINI GRINDER SET "
        "được bố trí theo chiều dọc trong ảnh tham chiếu. "
        "Đây là vật thể nhận dạng chính của A. "
        "Khi ảnh bị mờ, hãy ưu tiên hình dạng hộp chữ nhật cao màu trắng, nền trắng, "
        "các chữ màu tím đậm và bố cục chữ dọc thay vì yêu cầu đọc chính xác từng ký tự. "
        "\n\n"
        "Không yêu cầu ảnh camera phải giống ảnh tham chiếu theo từng pixel. "
        "Góc nhìn, khoảng cách, ánh sáng, kích thước vật thể trong khung hình "
        "và mức độ mờ có thể khác ảnh tham chiếu. "
        "Có thể nhận dạng dựa trên một phần vật thể nếu các đặc điểm chính đủ đặc trưng. "
    )

    return (
        "Bạn là AI hỗ trợ điều hướng cho robot giao hàng tự hành trong nhà. "
        f"Robot hiện đang ở phase {phase}. "
        f"Mục tiêu hợp lệ hiện tại là {target}. "
        f"Không được coi {other} là mục tiêu hiện tại. "
        "\n\n"
        "NHIỆM VỤ NHẬN DẠNG: "
        "so sánh ảnh CAMERA HIỆN TẠI với ảnh tham chiếu A và B. "
        "Không chỉ đọc chữ; hãy kết hợp hình dáng, màu sắc, bố cục, vật thể, "
        "logo/nhãn và các đặc điểm nổi bật. "
        "Nếu ảnh hơi mờ, hãy ưu tiên các đặc điểm hình ảnh lớn và ổn định. "
        "Nếu vật thể chỉ xuất hiện một phần nhưng vẫn có các đặc điểm nhận dạng mạnh, "
        "vẫn có thể xác định mục tiêu. "
        "\n\n"
        + reference_description +
        "\n"
        "QUY TẮC PHASE: "
        f"Trong phase {phase}, chỉ được trả TARGET:{target} nếu camera có bằng chứng "
        f"đủ rõ rằng đang nhìn thấy điểm {target} và mục tiêu nằm trong hướng tiếp cận phía trước của robot. "
        f"Nếu mục tiêu {target} chỉ nằm lệch ngoài hướng đi hoặc chưa thể xác nhận là vật thể robot đang tiếp cận, "
        "trả TARGET:NONE hoặc chọn hướng LEFT/RIGHT phù hợp. "
        f"Nếu nhìn thấy {other}, không được trả {other} vì {other} không phải mục tiêu hiện tại. "
        "Nếu không đủ bằng chứng để phân biệt mục tiêu hiện tại với môi trường xung quanh, "
        "trả TARGET:NONE. "
        "Không được tự chuyển A thành B hoặc B thành A. "
        "\n\n"
        "ĐIỀU KHIỂN: "
        "Nếu mục tiêu hiện tại ở giữa hướng đi, COMMAND:FORWARD. "
        "Nếu mục tiêu hiện tại lệch rõ bên trái, COMMAND:LEFT. "
        "Nếu mục tiêu hiện tại lệch rõ bên phải, COMMAND:RIGHT. "
        "Nếu chưa nhận dạng được mục tiêu nhưng vẫn có thể tiếp tục di chuyển, "
        "COMMAND:FORWARD và TARGET:NONE. "
        "Không dùng BACKWARD để tránh vật cản; STM32 xử lý việc lùi. "
        "Không ước lượng khoảng cách bằng cm từ ảnh. "
        "HC-SR04 trên STM32 đo khoảng cách thực tế. Khi TARGET hiện tại đã được camera xác nhận và nằm đúng hướng tiếp cận, STM32 sẽ dùng HC-SR04 để dừng tại 15 cm. "
        "Nếu TARGET chưa được camera xác nhận, HC-SR04 ở mức 25 cm là ngưỡng tránh vật cản. "
        "Chỉ dùng COMMAND:STOP khi ảnh thực sự không đủ thông tin để chọn hướng an toàn. "
        "\n\n"
        "ĐỊNH DẠNG BẮT BUỘC: "
        "chỉ trả đúng một dòng: TARGET:X;COMMAND:Y. "
        "X chỉ được là NONE, A hoặc B. "
        "Y chỉ được là FORWARD, BACKWARD, LEFT, RIGHT hoặc STOP. "
        "Không giải thích. Không Markdown."
    )


def build_visual_input(base64_image, reference_a, reference_b):
    """
    Tạo input có nhãn rõ ràng cho từng ảnh.

    Thứ tự:
        1. CAMERA HIỆN TẠI
        2. THAM CHIẾU A
        3. THAM CHIẾU B
    """

    content = [
        {
            "type": "input_text",
            "text": (
                "ẢNH 1 = CAMERA HIỆN TẠI CỦA ROBOT.\n"
                "ẢNH 2 = ẢNH THAM CHIẾU ĐIỂM A.\n"
                "ẢNH 3 = ẢNH THAM CHIẾU ĐIỂM B.\n\n"
                "Hãy so sánh ẢNH 1 với ẢNH 2 và ẢNH 3 theo hướng dẫn.\n"
                "Không cần giống pixel; hãy tìm các đặc điểm nhận dạng ổn định.\n"
                "Nếu ảnh camera hơi mờ, hãy tập trung vào hình dạng, màu sắc và bố cục lớn."
            )
        },
        {
            "type": "input_image",
            "image_url": "data:image/jpeg;base64," + base64_image,
            "detail": "high"
        }
    ]

    if reference_a is not None:
        content.append({
            "type": "input_text",
            "text": (
                "ẢNH 2 — THAM CHIẾU A.\n"
                "Đặc điểm chính: hộp giấy cao màu trắng, chữ tím đậm, "
                "dòng MINI GRINDER SET và bố cục chữ dọc."
            )
        })
        content.append({
            "type": "input_image",
            "image_url": reference_a,
            "detail": "high"
        })

    if reference_b is not None:
        content.append({
            "type": "input_text",
            "text": (
                "ẢNH 3 — THAM CHIẾU B.\n"
                "Đặc điểm chính: bình nước thân đen hình trụ, nắp bạc kim loại, "
                "vòng trắng ở cổ và nhãn trắng có vùng đỏ SUS 316."
            )
        })
        content.append({
            "type": "input_image",
            "image_url": reference_b,
            "detail": "high"
        })

    return content


# ============================================================
# PARSE AI RESULT
# ============================================================

def parse_ai_response(text):

    target = "NONE"
    command = "FORWARD"

    text = text.strip().upper()

    for part in text.split(";"):
        part = part.strip()

        if part.startswith("TARGET:"):
            value = part[7:].strip()
            if value in {"NONE", "A", "B"}:
                target = value

        elif part.startswith("COMMAND:"):
            value = part[8:].strip()
            if value in VALID_COMMANDS:
                command = value

    # AI không được dùng BACKWARD cho tránh vật cản.
    if command == "BACKWARD":
        command = "FORWARD"

    # Không cho AI xác nhận sai mục tiêu theo phase.
    if delivery_phase == PHASE_OUTBOUND and target == "A":
        target = "NONE"

    if delivery_phase == PHASE_RETURN and target == "B":
        target = "NONE"

    if delivery_phase == PHASE_DONE:
        target = "NONE"
        command = "STOP"

    return target, command


def build_robot_message(target, command, sequence):
    return f"SEQ:{sequence};TARGET:{target};COMMAND:{command}\n"


def recv_line(sock, timeout=5.0, max_bytes=512):

    old_timeout = sock.gettimeout()
    sock.settimeout(timeout)
    data = bytearray()

    try:
        while len(data) < max_bytes:
            packet = sock.recv(1)

            if not packet:
                break

            data.extend(packet)

            if packet == b"\n":
                break

    finally:
        sock.settimeout(old_timeout)

    return data.decode(
        "utf-8",
        errors="replace"
    ).strip()


def parse_ack(text):

    result = {}

    for part in text.strip().upper().split(";"):
        if ":" in part:
            key, value = part.split(":", 1)
            result[key] = value

    return result


# ============================================================
# RECEIVE EXACT NUMBER OF BYTES
# ============================================================

def recv_exact(sock, size):

    data = b""

    while len(data) < size:

        packet = sock.recv(
            min(4096, size - len(data))
        )

        if not packet:
            raise ConnectionError(
                "ESP32-CAM disconnected."
            )

        data += packet

    return data


# ============================================================
# LOAD REFERENCE FILES
# ============================================================

load_reference_paths()
print_reference_status()


# ============================================================
# CREATE TCP SERVER
# ============================================================

server = socket.socket(
    socket.AF_INET,
    socket.SOCK_STREAM
)

server.setsockopt(
    socket.SOL_SOCKET,
    socket.SO_REUSEADDR,
    1
)

server.bind(
    (SERVER_IP, SERVER_PORT)
)

server.listen(5)


# ============================================================
# START MESSAGE
# ============================================================

print("=================================")
print("ROBOT AI DELIVERY SERVER")
print("=================================")
print("TCP Server: 0.0.0.0:10000")
print("OpenAI Vision: READY")
print("Model:", OPENAI_MODEL)
print("Initial phase: A -> B")
print("STM32 obstacle threshold: 25 cm")
print("STM32 delivery stop threshold: 15 cm")
print("STM32 reverse distance when blocked: 10 cm")
print("Waiting for ESP32-CAM...")
print()


# ============================================================
# MAIN LOOP
# ============================================================

while True:

    esp32_socket = None

    try:

        # ----------------------------------------------------
        # WAIT FOR ESP32
        # ----------------------------------------------------

        esp32_socket, esp32_address = server.accept()

        print("---------------------------------")
        print("ESP32-CAM connected!")
        print("IP:", esp32_address[0])
        print("Port:", esp32_address[1])
        print("---------------------------------")

        image_size = None
        for _ in range(16):
            header = recv_line(esp32_socket, timeout=8.0, max_bytes=256)

            if not header:
                raise ConnectionError("ESP32-CAM disconnected before IMAGE_SIZE header.")

            print("TCP header <- ESP32-CAM:", repr(header))

            if header.startswith("EVENT:"):
                event_name = header.split(":", 1)[1].strip().upper()
                print("STM32 EVENT:", event_name)

                # B_REACHED is arrival at B; STM32 waits there for 10 seconds.
                # RETURN is emitted when STM32 actually starts the return phase.
                if event_name == "RETURN":
                    delivery_phase = PHASE_RETURN
                    print("DELIVERY PHASE -> RETURN (B -> A)")
                elif event_name == "DONE":
                    delivery_phase = PHASE_DONE
                    print("DELIVERY PHASE -> DONE")
                elif event_name in {"B_REACHED", "A_REACHED", "SEARCH_FAILED"}:
                    print("Delivery event received:", event_name)
                else:
                    print("Unrecognized STM32 event:", event_name)
                continue

            if header.startswith("IMAGE_SIZE:"):
                size_text = header.split(":", 1)[1].strip()
                try:
                    image_size = int(size_text)
                except ValueError as exc:
                    raise ValueError(f"IMAGE_SIZE không hợp lệ: {header!r}") from exc
                break

            raise ValueError(f"Header TCP không đúng giao thức: {header!r}")

        if image_size is None:
            raise TimeoutError("Không nhận được IMAGE_SIZE sau khi đọc các event.")

        print("Image size:", image_size, "bytes")

        # ----------------------------------------------------
        # CHECK IMAGE SIZE
        # ----------------------------------------------------

        if image_size <= 0:

            print("Invalid image size.")
            command_sequence += 1
            esp32_socket.sendall(
                build_robot_message("NONE", "STOP", command_sequence).encode("utf-8")
            )
            continue

        if image_size > MAX_IMAGE_SIZE:

            print(
                "Image too large:",
                image_size
            )

            command_sequence += 1
            esp32_socket.sendall(
                build_robot_message("NONE", "STOP", command_sequence).encode("utf-8")
            )

            continue

        # ----------------------------------------------------
        # RECEIVE JPEG
        # ----------------------------------------------------

        image_data = recv_exact(
            esp32_socket,
            image_size
        )

        print(
            "Image received:",
            len(image_data),
            "bytes"
        )

        # ----------------------------------------------------
        # SAVE CURRENT CAMERA IMAGE
        # ----------------------------------------------------

        image_path = os.path.join(
            BASE_DIR,
            IMAGE_FOLDER,
            "robot.jpg"
        )

        with open(
            image_path,
            "wb"
        ) as image_file:
            image_file.write(image_data)

        print(
            "Image saved:",
            image_path
        )

        # ----------------------------------------------------
        # CONVERT CURRENT IMAGE TO BASE64
        # ----------------------------------------------------

        base64_image = base64.b64encode(
            image_data
        ).decode("utf-8")

        # ----------------------------------------------------
        # LOAD A/B REFERENCES
        # ----------------------------------------------------

        reference_a = load_reference_image(
            REFERENCE_A_IMAGE
        )

        reference_b = load_reference_image(
            REFERENCE_B_IMAGE
        )

        if reference_a is None:
            print("WARNING: A reference image is unavailable.")

        if reference_b is None:
            print("WARNING: B reference image is unavailable.")

        # ----------------------------------------------------
        # BUILD VISION INPUT
        # ----------------------------------------------------

        image_content = build_visual_input(
            base64_image,
            reference_a,
            reference_b
        )

        print()
        print("Sending current image + A/B references to OpenAI Vision...")
        print("Current phase:", delivery_phase)
        print("Allowed target:",
              "B" if delivery_phase == PHASE_OUTBOUND
              else "A" if delivery_phase == PHASE_RETURN
              else "NONE")

        # ----------------------------------------------------
        # OPENAI VISION
        # ----------------------------------------------------

        response = client.responses.create(
            model=OPENAI_MODEL,
            instructions=build_phase_instruction(),
            input=[
                {
                    "role": "user",
                    "content": image_content
                }
            ],
            timeout=AI_TIMEOUT_SECONDS
        )

        # ----------------------------------------------------
        # GET AI RESULT
        # ----------------------------------------------------

        ai_response = response.output_text.strip()

        print()
        print("=================================")
        print("RAW OPENAI RESULT:")
        print(repr(ai_response))
        print("=================================")

        # ----------------------------------------------------
        # PARSE AI RESULT
        # ----------------------------------------------------

        target, command = parse_ai_response(
            ai_response
        )

        command = validate_command(command)

        command_sequence += 1

        response_message = build_robot_message(
            target,
            command,
            command_sequence
        )

        # ----------------------------------------------------
        # SEND TO ESP32-CAM
        # ----------------------------------------------------

        esp32_socket.sendall(
            response_message.encode("utf-8")
        )

        print(
            "TX -> ESP32-CAM:",
            response_message.strip()
        )

        # ----------------------------------------------------
        # WAIT STM32 ACK
        # ----------------------------------------------------

        ack_text = recv_line(
            esp32_socket,
            timeout=5.0
        )

        print(
            "ACK <- ESP32-CAM:",
            ack_text
        )

        ack = parse_ack(
            ack_text
        )

        ack_ok = (
            ack.get("ACK") == "STM32"
            and ack.get("SEQ") == str(command_sequence)
        )

        if ack_ok:
            print(
                "STM32 ACK OK:",
                command_sequence
            )
        else:
            print(
                "WARNING: STM32 ACK TIMEOUT/INVALID"
            )

        print(
            "AI TARGET:",
            target
        )

        print(
            "AI COMMAND:",
            command
        )

    except Exception as e:

        print()
        print("ERROR:")
        print(repr(e))

        # ----------------------------------------------------
        # FAIL-SAFE
        # ----------------------------------------------------

        if esp32_socket is not None:

            try:
                # Frame hợp lệ với parser của ESP32/STM32.
                command_sequence += 1
                fail_safe = build_robot_message(
                    "NONE",
                    "STOP",
                    command_sequence
                )

                esp32_socket.sendall(
                    fail_safe.encode("utf-8")
                )

                print(
                    "FAIL-SAFE -> ESP32-CAM:",
                    fail_safe.strip()
                )

            except Exception:
                pass

    finally:

        if esp32_socket is not None:

            try:
                esp32_socket.close()
            except Exception:
                pass

        print()
        print("Connection closed.")
        print("Waiting for ESP32-CAM...")
        print()
