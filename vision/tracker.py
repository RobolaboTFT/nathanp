import cv2
import numpy as np
import logging
from typing import Callable, Optional
from ultralytics import YOLO

logger = logging.getLogger(__name__)

class VisionTracker:
    """
    Gère la capture vidéo, l'inférence YOLO pour détecter les robots,
    et le calcul de leurs coordonnées spatiales.
    """
    def __init__(
        self, 
        model_path: str = "best5.pt",
        camera_index: int = 0,
        capture_width: int = 1280,
        capture_height: int = 720,
        display_width: int = 480,
        display_height: int = 320,
        min_confidence: float = 0.5
    ):
        self.model_path = model_path
        self.camera_index = camera_index
        self.capture_width = capture_width
        self.capture_height = capture_height
        self.display_width = display_width
        self.display_height = display_height
        # Detections below this YOLO confidence are ignored (YOLO keeps everything >= 0.25 by default)
        self.min_confidence = min_confidence
        
        self.model: Optional[YOLO] = None
        self.cap: Optional[cv2.VideoCapture] = None
        
        # Callbacks pour injecter les données dans l'orchestrateur externe
        self.on_robot_detected: Optional[Callable[[int, float, float], None]] = None
        # (image annotée RGB redimensionnée pour l'UI, image brute BGR de la caméra)
        self.on_frame_ready: Optional[Callable[[np.ndarray, np.ndarray], None]] = None

    def start(self) -> bool:
        """Initialise le modèle IA et ouvre le flux vidéo."""
        try:
            logger.info(f"Chargement du modèle YOLO : {self.model_path}")
            self.model = YOLO(self.model_path)
            
            logger.info(f"Ouverture de la caméra index {self.camera_index}")
            # Note: cv2.CAP_AVFOUNDATION est spécifique à macOS. 
            # Pour une compatibilité multiplateforme, on laisse OpenCV choisir le meilleur backend par défaut, 
            # ou on le passe en paramètre de configuration si nécessaire.
            self.cap = cv2.VideoCapture(self.camera_index) 
            self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.capture_width)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.capture_height)
            
            if not self.cap.isOpened():
                logger.error("Impossible d'ouvrir le flux vidéo.")
                return False
                
            return True
        except Exception as e:
            logger.error(f"Erreur lors de l'initialisation de la vision : {e}")
            return False

    def stop(self) -> None:
        """Libère les ressources matérielles."""
        if self.cap and self.cap.isOpened():
            self.cap.release()
            logger.info("Flux vidéo libéré.")

    def process_next_frame(self) -> None:
        """
        Lit une frame, exécute l'inférence, calcule les positions
        et déclenche les callbacks correspondants.
        """
        if not self.cap or not self.cap.isOpened() or not self.model:
            return

        ret, frame = self.cap.read()
        if not ret or frame is None:
            logger.debug("Frame ignorée ou illisible.")
            return

        # Inférence YOLO
        results = self.model(frame, verbose=False)
        
        # Dimensions réelles de la frame lue (sécurité au cas où la caméra ignore nos requêtes de taille)
        h, w = frame.shape[:2]

        # Garder UNE seule détection par robot : la plus confiante, et seulement si elle
        # dépasse min_confidence. Avant, chaque box était envoyée : un faux positif de la même
        # classe faisait "téléporter" le robot à l'autre bout de la piscine dans la même frame.
        best = {}  # robot_id -> (confidence, scaled_cx, scaled_cy)
        for res in results:
            for box in res.boxes:
                conf = float(box.conf)
                if conf < self.min_confidence:
                    continue

                # Récupération des coordonnées de la bounding box
                x1, y1, x2, y2 = box.xyxy[0].tolist()
                
                # Calcul du centre
                cx = (x1 + x2) / 2.0
                cy = (y1 + y2) / 2.0
                
                # Mise à l'échelle par rapport aux dimensions d'affichage cibles
                scaled_cx = self.display_width * (cx / w)
                scaled_cy = self.display_height * (cy / h)
                
                # L'IA classe les robots de 0 à 4. Les IDs système vont de 1 à 5.
                robot_id = int(box.cls) + 1

                if robot_id not in best or conf > best[robot_id][0]:
                    best[robot_id] = (conf, scaled_cx, scaled_cy)

        # Transmission des coordonnées via callback (une position par robot et par frame)
        if self.on_robot_detected:
            for robot_id, (_, scaled_cx, scaled_cy) in best.items():
                self.on_robot_detected(robot_id, scaled_cx, scaled_cy)

        # Transmission de l'image annotée pour l'UI
        if self.on_frame_ready:
            # results[0].plot() génère l'image avec les bounding boxes
            annotated_frame = results[0].plot()
            # Redimensionnement et conversion BGR (OpenCV) vers RGB (Tkinter/Standard)
            resized_frame = cv2.resize(annotated_frame, (self.display_width, self.display_height))
            rgb_frame = cv2.cvtColor(resized_frame, cv2.COLOR_BGR2RGB)
            
            # frame : image brute, sans annotations ni redimensionnement
            self.on_frame_ready(rgb_frame, frame)