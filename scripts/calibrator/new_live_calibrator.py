import cv2
import cv2.aruco as aruco
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
import os
import time
 
 
 
# ─── 1. PARAMETERS ──────────────────────────────────────────────────────────
IMAGE_TOPIC = "/camera/front"
MIN_CORNERS = 6
TARGET_SAMPLES = 20          # Kalibrasyon için hedeflenen kare sayısı
MIN_REQUIRED_SAMPLES = 10    # Kalibrasyona izin verilen minimum kare sayısı
CAPTURE_COOLDOWN = 1.0       # Otomatik yakalamada iki kare arası bekleme (sn)
AUTO_CAPTURE = False         # False: SPACE ile yakala, C ile kalibre et
                             # True : kendisi yakalar, hedefe ulasinca kalibre eder
MIN_MOVE_RATIO = 0.015       # Yeni kare oncekilerden en az bu kadar farkli olmali
                             # (koselerin ortalama kaymasi / goruntu genisligi)
AUTO_FINISH_AFTER = 15.0     # Otomatik mod: bu kadar sn yeni kare gelmezse eldekiyle bitir
MIN_TILT_SPREAD = 20.0       # Kareler arasi en buyuk egim farki en az bu olmali (derece)
SHOW_WINDOW = bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
 
aruco_dict = aruco.getPredefinedDictionary(aruco.DICT_6X6_250)
# Görseldeki tahta 5 sütun x 7 satır (fiziksel ölçüleri gerekirse güncelle)
board = aruco.CharucoBoard((5, 7), 0.15, 0.075, aruco_dict)
 
 
 
OPENCV_MAJOR = int(cv2.__version__.split('.')[0])
OPENCV_MINOR = int(cv2.__version__.split('.')[1])
if (OPENCV_MAJOR, OPENCV_MINOR) < (4, 7):
    raise SystemExit(f"OpenCV 4.7 veya ustu gerekli, kurulu olan: {cv2.__version__}")
 
 
 
 
def image_to_bgr(msg):
    """sensor_msgs/Image -> BGR numpy goruntusu (cv_bridge gerektirmez)."""
    channels = {"bgr8": 3, "rgb8": 3, "bgra8": 4, "rgba8": 4, "mono8": 1}
    to_bgr = {"rgb8": cv2.COLOR_RGB2BGR, "bgra8": cv2.COLOR_BGRA2BGR,
              "rgba8": cv2.COLOR_RGBA2BGR, "mono8": cv2.COLOR_GRAY2BGR}
    if msg.encoding not in channels:
        raise ValueError(f"desteklenmeyen goruntu formati: {msg.encoding}")
    n = channels[msg.encoding]
    # step: satir basina byte, satir sonunda dolgu olabilir
    rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    img = rows[:, :msg.width * n]
    img = img.reshape((msg.height, msg.width) if n == 1 else (msg.height, msg.width, n))
    if msg.encoding == "bgr8":
        return img.copy()
    return cv2.cvtColor(img.copy(), to_bgr[msg.encoding])
 
 
class BoardFinder:
    """Board'u once oldugu gibi, bulamazsa kontrasti artirip/buyuterek arar."""
 
    GOOD_ENOUGH = 12      # bu kadar kose bulununca diger yontemler denenmez
 
    def __init__(self):
        self.detector = aruco.CharucoDetector(board)
        self.clahe = cv2.createCLAHE(3.0, (8, 8))
 
    def detect(self, gray):
        """(koseler Nx1x2 | None, id'ler Nx1 | None, marker sayisi)"""
        corners, ids, _, marker_ids = self.detector.detectBoard(gray)
        markers = 0 if marker_ids is None else len(marker_ids)
        if markers < 4 or corners is None or ids is None or len(ids) == 0:
            return None, None, markers
        # OpenCV 5 dizileri farkli bicimde donduruyor; 4.x bicimine getir
        return (np.asarray(corners, np.float32).reshape(-1, 1, 2),
                np.asarray(ids, np.int32).reshape(-1, 1), markers)
 
    def find(self, gray):
        best = (None, None, 0)
        scales = (1, 2) if gray.shape[1] <= 1280 else (1,)
        for scale in scales:
            for enhance in (False, True):
                img = self.clahe.apply(gray) if enhance else gray
                if scale > 1:
                    img = cv2.resize(img, None, fx=scale, fy=scale,
                                     interpolation=cv2.INTER_CUBIC)
                corners, ids, markers = self.detect(img)
                if corners is not None and scale > 1:
                    corners = (corners + 0.5) / scale - 0.5
                n = 0 if ids is None else len(ids)
                best_n = 0 if best[1] is None else len(best[1])
                if (n, markers) > (best_n, best[2]):
                    best = (corners, ids, markers)
                if n >= self.GOOD_ENOUGH:
                    return best
        return best
 
    def diagnose(self, gray):
        """Board neden bulunamiyor? Satir listesi dondurur."""
        lo, hi = np.percentile(gray, (1, 99))
        lines = [f"goruntu {gray.shape[1]}x{gray.shape[0]}, parlaklik {lo:.0f}-{hi:.0f}",
                 f"normal: {self.find(gray)[2]} marker",
                 f"aynalanmis: {self.find(gray[:, ::-1].copy())[2]} marker",
                 f"renkleri ters: {self.find(255 - gray)[2]} marker"]
        big = cv2.resize(gray, None, fx=2, fy=2, interpolation=cv2.INTER_CUBIC)
        for name in ("DICT_4X4_1000", "DICT_5X5_1000", "DICT_6X6_1000", "DICT_7X7_1000",
                     "DICT_ARUCO_ORIGINAL", "DICT_APRILTAG_36H11"):
            d = aruco.getPredefinedDictionary(getattr(aruco, name))
            found, ids, _ = aruco.ArucoDetector(d).detectMarkers(big)
            if ids is not None and len(ids) >= 3:
                size = np.mean([cv2.arcLength(np.asarray(c, np.float32).reshape(-1, 1, 2), True)
                                for c in found]) / 8
                lines.append(f"{name}: {len(ids)} marker, ortalama {size:.0f} piksel, "
                             f"id {sorted(np.asarray(ids).ravel().tolist())}")
        return lines
 
 
class CharucoCalibratorNode(Node):
    def __init__(self):
        super().__init__('charuco_calibrator_node')
 
        self.subscription = self.create_subscription(
            Image,
            IMAGE_TOPIC,
            self.image_callback,
            qos_profile_sensor_data
        )
 
        self.all_object_points = []
        self.all_image_points = []
        self.image_size = None
        self.last_capture_time = 0.0
 
        self.sample_corners = []      # her kare icin {kose id: piksel konumu}
        self.finder = BoardFinder()
 
        self.get_logger().info(
            f"OpenCV {cv2.__version__} | "
            f"'{IMAGE_TOPIC}' dinleniyor..."
        )
        self.get_logger().info(
            "Kontroller: [SPACE] Manuel kare al | [C] Kalibrasyonu baslat | [D] Teshis | [Q] Cikis"
        )
 
    def image_callback(self, msg: Image):
        try:
            frame = image_to_bgr(msg)
        except Exception as e:
            self.get_logger().error(f"Goruntu donusturme hatasi: {e}")
            return
 
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        if self.image_size is None:
            self.image_size = gray.shape[::-1]  # (width, height)
 
        # ── Marker & ChArUco Detection ──────────────────────────────────────
        charuco_corners, charuco_ids, marker_count = self.finder.find(gray)
 
        # ── Görselleştirme ──────────────────────────────────────────────────
        vis = frame.copy()
        valid_detection = (
            charuco_corners is not None
            and charuco_ids is not None
            and len(charuco_corners) >= MIN_CORNERS
        )
 
        if valid_detection:
            aruco.drawDetectedCornersCharuco(vis, charuco_corners, charuco_ids)
 
        sample_count = len(self.all_image_points)
        status_color = (0, 255, 0) if valid_detection else (0, 0, 255)
        cv2.putText(
            vis,
            f"Samples: {sample_count}/{TARGET_SAMPLES} | Markers: {marker_count} | Corners: "
            f"{len(charuco_corners) if charuco_corners is not None else 0}",
            (15, 35),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8,
            status_color,
            2
        )
        cv2.putText(
            vis,
            "SPACE: Capture | C: Calibrate | D: Diagnose | Q: Quit",
            (15, 70),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            (255, 255, 0),
            2
        )
 
        key = 255
        if SHOW_WINDOW:
            cv2.imshow("ROS2 ChArUco Calibration", vis)
            key = cv2.waitKey(1) & 0xFF
            if ord('A') <= key <= ord('Z'):   # Caps Lock acikken de calissin
                key += 32
 
        now = time.time()
        manual = key == ord(' ')
        auto = AUTO_CAPTURE and (now - self.last_capture_time) >= CAPTURE_COOLDOWN
 
        if manual and not valid_detection:
            self.get_logger().warn(
                f"Kare alinmadi: {marker_count} marker bulundu, kose sayisi yetersiz. "
                "Board'u yaklastir ya da D ile teshis al."
            )
        elif valid_detection and (manual or auto):
            self.try_capture(charuco_corners, charuco_ids, now, manual)
 
        # C'ye basilinca, otomatik modda ise kareler tamamlaninca kalibre et
        count = len(self.all_image_points)
        target_reached = AUTO_CAPTURE and (
            count >= TARGET_SAMPLES
            or (count >= MIN_REQUIRED_SAMPLES
                and time.time() - self.last_capture_time > AUTO_FINISH_AFTER)
        )
        if key == ord('c') or target_reached:
            if len(self.all_image_points) < MIN_REQUIRED_SAMPLES:
                self.get_logger().warn(
                    f"Yetersiz kare! ({len(self.all_image_points)}/{MIN_REQUIRED_SAMPLES}). "
                    "Biraz daha farkli acilardan goster."
                )
            elif self.run_calibration():
                rclpy.shutdown()
            else:
                self.all_object_points.clear()
                self.all_image_points.clear()
                self.sample_corners.clear()
        elif key == ord('d'):
            cv2.imwrite("teshis.png", frame)
            for line in self.finder.diagnose(gray) + ["ham kare: teshis.png"]:
                self.get_logger().info(f"[TESHIS] {line}")
        elif key == ord('q'):
            self.get_logger().info("Kullanici tarafindan sonlandirildi.")
            rclpy.shutdown()
 
    def try_capture(self, corners, ids, now, manual):
        pts = corners.reshape(-1, 2)
        current = dict(zip(ids.ravel().tolist(), pts))
 
        # Koseler tek bir cizgi uzerindeyse kalibrasyonda kullanilamaz
        obj_points, img_points = board.matchImagePoints(corners, ids)
        xy = obj_points.reshape(-1, 3)[:, :2]
        if np.linalg.matrix_rank(xy - xy.mean(axis=0), tol=1e-6) < 2:
            if manual:
                self.get_logger().warn("Kare alinmadi: koseler tek cizgi uzerinde.")
            return
 
        # Oncekilerle neredeyse ayni olan kare yeni bilgi vermez
        limit = MIN_MOVE_RATIO * self.image_size[0]
        for old in self.sample_corners:
            common = current.keys() & old.keys()
            if common and np.mean(
                [np.linalg.norm(current[k] - old[k]) for k in common]
            ) < limit:
                if manual:
                    self.get_logger().warn(
                        "Kare alinmadi: oncekine cok benziyor, board'u oynat."
                    )
                return
 
        self.all_object_points.append(obj_points)
        self.all_image_points.append(img_points)
        self.sample_corners.append(current)
        self.last_capture_time = now
        self.get_logger().info(
            f"[OK] Kare yakalandi ({len(self.all_image_points)}/{TARGET_SAMPLES}) "
            f"— {len(pts)} kose"
        )
 
    def run_calibration(self):
        """Kalibre eder. Sonuc guvenilirse kaydedip True dondurur."""
        self.get_logger().info("Matematiksel optimizasyon yapiliyor...")
 
        flags = 0  # cv2.CALIB_RATIONAL_MODEL
        ret, camera_matrix, dist_coeffs, rvecs, tvecs = cv2.calibrateCamera(
            objectPoints=self.all_object_points,
            imagePoints=self.all_image_points,
            imageSize=self.image_size,
            cameraMatrix=None,
            distCoeffs=None,
            flags=flags
        )
 
        # Dusuk RMS tek basina yetmez: board farkli egimlerle gosterildi mi,
        # bulunan yatay gorus acisi makul mu?
        normals = np.array([cv2.Rodrigues(r)[0][:, 2] for r in rvecs])
        tilt = np.degrees(np.arccos(np.clip(normals @ normals.T, -1, 1))).max()
        hfov = np.degrees(2 * np.arctan(self.image_size[0] / (2 * camera_matrix[0, 0])))
        if tilt < MIN_TILT_SPREAD or not 10 < hfov < 170:
            self.get_logger().error(
                f"Sonuc guvenilmez (egim farki {tilt:.0f} derece, yatay FOV {hfov:.1f} derece), "
                "kaydedilmedi. Kareler sifirlandi; board'u daha egik acilarla goster."
            )
            return False
 
        print("\n" + "=" * 50)
        print(f"  Calibration RMS Error : {ret:.4f} pixels")
        print("=" * 50)
 
        if ret < 0.5:
            print("  Evaluation: EXCELLENT ✓")
        elif ret < 1.0:
            print("  Evaluation: GOOD ✓")
        elif ret < 2.0:
            print("  Evaluation: ACCEPTABLE (try more images)")
        else:
            print("  Evaluation: POOR ✗ — Review images!")
 
        print("\nCamera Matrix (fx, fy, cx, cy):")
        print(f"  fx = {camera_matrix[0,0]:.2f}  fy = {camera_matrix[1,1]:.2f}")
        print(f"  cx = {camera_matrix[0,2]:.2f}  cy = {camera_matrix[1,2]:.2f}")
        print(f"\nDistortion Coefficients:\n  {dist_coeffs.ravel()}")
 
        # .npz Kaydı
        np.savez(
            "camera_parameters.npz",
            cam_matrix=camera_matrix,
            dist_coeffs=dist_coeffs,
            rms_error=ret,
            image_size=self.image_size
        )
 
        # .yaml Kaydı — ROS2 camera_info formatı
        P = np.zeros((3, 4))
        P[:3, :3] = camera_matrix
 
        yaml_content = f"""image_width: {self.image_size[0]}
image_height: {self.image_size[1]}
camera_name: camera
camera_matrix:
  rows: 3
  cols: 3
  data: {camera_matrix.flatten().tolist()}
distortion_model: plumb_bob
distortion_coefficients:
  rows: 1
  cols: {dist_coeffs.shape[1]}
  data: {dist_coeffs.flatten().tolist()}
rectification_matrix:
  rows: 3
  cols: 3
  data: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
projection_matrix:
  rows: 3
  cols: 4
  data: {P.flatten().tolist()}
"""
        with open("camera_parameters.yaml", "w") as f:
            f.write(yaml_content)
 
        print("\nParameters saved:")
        print("  → camera_parameters.npz")
        print("  → camera_parameters.yaml  (ROS2 compatible)")
        return True
 
 
def main(args=None):
    rclpy.init(args=args)
    node = CharucoCalibratorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if SHOW_WINDOW:
            cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
 
 
if __name__ == '__main__':
    main()
 