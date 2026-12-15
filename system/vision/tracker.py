import os
import threading
import time
import cv2
import numpy as np
import logging
from typing import Callable, Optional

# Ultralytics checks internet access at import (DNS lookup), which can hang for a long time
# without a connection. The model is local, so skip it (set YOLO_OFFLINE=0 to re-enable).
os.environ.setdefault("YOLO_OFFLINE", "1")
from ultralytics import YOLO

logger = logging.getLogger(__name__)

class VisionTracker:
    """
    Gère la capture vidéo, l'inférence YOLO pour détecter les robots,
    et le calcul de leurs coordonnées spatiales.
    """
    def __init__(
        self, 
        model_path: str = "best9.pt",
        camera_index: int = 0,
        capture_width: int = 1280,
        capture_height: int = 720,
        display_width: int = 640,
        display_height: int = 360,
        min_confidence: float = 0.5,
        tracker_config: str = "bytetrack.yaml",
        min_hits: int = 3,
        vote_decay: float = 0.9,
        lost_patience: int = 15,
        max_jump: float = 75.0,
        device: str = "auto",
        camera_fps: int = 30,
        source: Optional[str] = None
    ):
        self.model_path = model_path
        self.camera_index = camera_index
        self.capture_width = capture_width
        self.capture_height = capture_height
        self.display_width = display_width
        self.display_height = display_height
        # Confiance moyenne récente qu'une track doit avoir pour prendre un robot ; elle le garde
        # tant qu'elle reste au-dessus de la moitié (ByteTrack suit aussi des boxes à 0.1)
        self.min_confidence = min_confidence

        # Suivi ByteTrack : relie les boxes d'une frame à l'autre (track ID), puis on décide
        # quelle track correspond à quel robot.
        self.tracker_config = tracker_config
        # Nombre de frames où une nouvelle track doit être vue avant de pouvoir représenter un robot
        self.min_hits = min_hits
        # Mémoire du vote de classe par track (0.9 ≈ les ~10 dernières frames comptent le plus)
        self.vote_decay = vote_decay
        # Pendant ce nombre de frames après la perte d'un robot, seule une track proche de sa
        # dernière position (max_jump, en pixels d'affichage) peut le reprendre
        self.lost_patience = lost_patience
        self.max_jump = max_jump
        self._reset_tracking()

        self.model: Optional[YOLO] = None
        self.cap: Optional[cv2.VideoCapture] = None

        # "auto": the GPU of the Mac (MPS, about 11 ms per frame on an M3) if available, else the CPU (22 ms)
        self.device = device
        self.camera_fps = camera_fps
        # A video file instead of the camera (tests): read at its own frame rate
        self.source = source
        self._source_period = 0.0

        # The capture and YOLO run in their own thread, not in the Tkinter loop: before, they waited
        # for the interface (and 30 ms more after each frame), which gave one position every ~280 ms.
        self._thread: Optional[threading.Thread] = None
        self._running = False
        # Timing of the last frames, logged every STATS_PERIOD_S (where the time goes)
        self._stats = {"frames": 0, "read": 0.0, "yolo": 0.0, "rest": 0.0, "since": time.monotonic()}
        
        # Callbacks pour injecter les données dans l'orchestrateur externe
        self.on_robot_detected: Optional[Callable[[int, float, float], None]] = None
        # (image annotée RGB redimensionnée pour l'UI, au ratio de la caméra ; image brute BGR de la caméra ;
        #  image annotée BGR en pleine résolution, pour les vidéos avec les rectangles du CNN)
        self.on_frame_ready: Optional[Callable[[np.ndarray, np.ndarray, np.ndarray], None]] = None

    def start(self) -> bool:
        """Initialise le modèle IA et ouvre le flux vidéo."""
        try:
            logger.info(f"Chargement du modèle YOLO : {self.model_path}")
            self.model = YOLO(self.model_path)
            self._reset_tracking()
            if self.device == "auto":
                try:
                    import torch
                    self.device = "mps" if torch.backends.mps.is_available() else "cpu"
                except Exception:
                    self.device = "cpu"
            logger.info(f"YOLO sur {self.device}")

            if self.source:
                self.cap = cv2.VideoCapture(self.source)
                if not self.cap.isOpened():
                    logger.error(f"Impossible d'ouvrir la vidéo {self.source}")
                    return False
                self._source_period = 1.0 / (self.cap.get(cv2.CAP_PROP_FPS) or 30.0)
                logger.info(f"Vidéo {self.source} à la place de la caméra")
                self._start_thread()
                return True

            logger.info(f"Ouverture de la caméra index {self.camera_index}")
            # Note: cv2.CAP_AVFOUNDATION est spécifique à macOS. 
            # Pour une compatibilité multiplateforme, on laisse OpenCV choisir le meilleur backend par défaut, 
            # ou on le passe en paramètre de configuration si nécessaire.
            self.cap = cv2.VideoCapture(self.camera_index) 
            self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.capture_width)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.capture_height)
            self.cap.set(cv2.CAP_PROP_FPS, self.camera_fps)

            if not self.cap.isOpened():
                logger.error("Impossible d'ouvrir le flux vidéo.")
                return False
            logger.info(f"Caméra : {int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))}x"
                        f"{int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))}, {self.cap.get(cv2.CAP_PROP_FPS):.0f} images/s annoncées")
            self._start_thread()
            return True
        except Exception as e:
            logger.error(f"Erreur lors de l'initialisation de la vision : {e}")
            return False

    def _start_thread(self) -> None:
        self._running = True
        self._thread = threading.Thread(target=self._run, name="vision", daemon=True)
        self._thread.start()

    def _run(self) -> None:
        """Thread de la vision : une frame après l'autre, sans attendre l'interface."""
        while self._running:
            try:
                if not self.process_next_frame():
                    time.sleep(0.01)   # pas de frame (caméra débranchée, fin de la vidéo)
            except Exception as e:
                logger.error(f"Vision : {e}")
                time.sleep(0.1)

    STATS_PERIOD_S = 5.0

    def _log_stats(self, t_read: float, t_yolo: float, t_rest: float) -> None:
        st = self._stats
        st["frames"] += 1
        st["read"] += t_read; st["yolo"] += t_yolo; st["rest"] += t_rest
        elapsed = time.monotonic() - st["since"]
        if elapsed >= self.STATS_PERIOD_S:
            n = st["frames"]
            logger.info(f"Vision : {n / elapsed:.1f} positions/s ; par frame : attente caméra "
                        f"{1000 * st['read'] / n:.0f} ms, YOLO ({self.device}) {1000 * st['yolo'] / n:.0f} ms, "
                        f"reste {1000 * st['rest'] / n:.0f} ms")
            self._stats = {"frames": 0, "read": 0.0, "yolo": 0.0, "rest": 0.0, "since": time.monotonic()}

    def stop(self) -> None:
        """Arrête le thread de la vision et libère les ressources matérielles."""
        self._running = False
        if self._thread and self._thread is not threading.current_thread():
            self._thread.join(timeout=2.0)
        if self.cap and self.cap.isOpened():
            self.cap.release()
            logger.info("Flux vidéo libéré.")

    def process_next_frame(self) -> bool:
        """
        Lit une frame, exécute l'inférence, calcule les positions
        et déclenche les callbacks correspondants (appelée par le thread de la vision).
        Renvoie False s'il n'y avait pas de frame.
        """
        if not self.cap or not self.cap.isOpened() or not self.model:
            return False

        t0 = time.perf_counter()
        ret, frame = self.cap.read()
        if not ret or frame is None:
            logger.debug("Frame ignorée ou illisible.")
            return False
        if self._source_period:
            # Vidéo de test, lue à sa vitesse réelle comme une caméra : une frame est disponible toutes
            # les source_period ; si le traitement est en retard, on saute les frames passées
            now = time.perf_counter()
            due = getattr(self, "_next_due", now)
            if now < due:
                time.sleep(due - now)
            else:
                skip = int((now - due) / self._source_period)
                for _ in range(skip):
                    self.cap.grab()
                due += skip * self._source_period
            self._next_due = due + self._source_period
        t1 = time.perf_counter()

        # Inférence YOLO + suivi ByteTrack (persist=True : les tracks sont conservées entre les frames)
        try:
            results = self.model.track(frame, persist=True, tracker=self.tracker_config, verbose=False,
                                       device=self.device)
        except Exception as e:
            if self.device == "cpu":
                raise
            logger.warning(f"YOLO sur {self.device} impossible ({e}) : passage sur le processeur")
            self.device = "cpu"
            results = self.model.track(frame, persist=True, tracker=self.tracker_config, verbose=False,
                                       device=self.device)
        t2 = time.perf_counter()

        # Dimensions réelles de la frame lue (sécurité au cas où la caméra ignore nos requêtes de taille)
        h, w = frame.shape[:2]
        # Repère d'affichage (display_width x display_height, même ratio que la caméra) : l'image y est
        # mise à l'échelle sans déformation, centrée, et les positions des robots utilisent la même
        # transformation, donc une position correspond exactement à un pixel de la vidéo du dashboard
        scale = min(self.display_width / w, self.display_height / h)
        off_x = (self.display_width - w * scale) / 2.0
        off_y = (self.display_height - h * scale) / 2.0

        tracks = []  # (track_id, classe 0-4, confiance, box xyxy, scaled_cx, scaled_cy)
        boxes = results[0].boxes
        if boxes.id is not None:  # None tant qu'aucune track n'est confirmée
            for track_id, cls, conf, xyxy in zip(boxes.id.int().tolist(), boxes.cls.int().tolist(),
                                                 boxes.conf.tolist(), boxes.xyxy.tolist()):
                x1, y1, x2, y2 = xyxy
                # Centre de la box, exprimé dans le repère d'affichage
                scaled_cx = off_x + scale * (x1 + x2) / 2.0
                scaled_cy = off_y + scale * (y1 + y2) / 2.0
                tracks.append((track_id, cls, conf, xyxy, scaled_cx, scaled_cy))

        assigned = self._assign_tracks(tracks)  # robot_id -> track_id

        # Transmission des coordonnées via callback (une position par robot et par frame)
        by_id = {t[0]: t for t in tracks}
        if self.on_robot_detected:
            for robot_id, track_id in assigned.items():
                _, _, _, _, scaled_cx, scaled_cy = by_id[track_id]
                self.on_robot_detected(robot_id, scaled_cx, scaled_cy)

        # Transmission de l'image annotée pour l'UI
        if self.on_frame_ready:
            annotated_frame = self._draw(frame, tracks, assigned)
            # Redimensionnement en gardant le ratio de la caméra (pas de déformation),
            # puis conversion BGR (OpenCV) vers RGB (Tkinter/Standard)
            resized_frame = cv2.resize(annotated_frame, (round(w * scale), round(h * scale)),
                                       interpolation=cv2.INTER_AREA)
            rgb_frame = cv2.cvtColor(resized_frame, cv2.COLOR_BGR2RGB)
            
            # frame : image brute, sans annotations ni redimensionnement
            self.on_frame_ready(rgb_frame, frame, annotated_frame)
        self._log_stats(t1 - t0, t2 - t1, time.perf_counter() - t2)
        return True

    def _reset_tracking(self) -> None:
        """Oublie toutes les tracks (au démarrage ou au changement de modèle)."""
        self._frame_idx = 0
        self._votes = {}       # track_id -> np.array(5) : votes de classe pondérés par la confiance
        self._hits = {}        # track_id -> nombre de frames où la track a été vue
        self._conf = {}        # track_id -> moyenne glissante de la confiance
        self._last_seen = {}   # track_id -> dernière frame où la track a été vue
        self._owner = {}       # robot_id -> track_id qui représente ce robot
        self._robot_pos = {}   # robot_id -> (frame, scaled_cx, scaled_cy) dernière position envoyée

    def _assign_tracks(self, tracks) -> dict:
        """
        Décide quelle track représente quel robot. Règles :
        - le nom d'une track est le vote majoritaire de ses dernières frames, pas la classe
          de la frame courante (une erreur ponctuelle ne la renomme pas) ;
        - un robot garde sa track tant qu'elle est visible ;
        - une nouvelle track ne prend un robot qu'après min_hits frames, et seulement près de
          sa dernière position s'il a été perdu il y a moins de lost_patience frames.
        Une fausse box isolée à l'autre bout de la piscine ne déplace donc plus le robot.
        """
        self._frame_idx += 1
        label = {}
        for track_id, cls, conf, _, _, _ in tracks:
            votes = self._votes.get(track_id, np.zeros(len(self.model.names) if self.model else 5))
            votes = votes * self.vote_decay
            votes[cls] += conf
            self._votes[track_id] = votes
            self._hits[track_id] = self._hits.get(track_id, 0) + 1
            self._conf[track_id] = 0.7 * self._conf.get(track_id, conf) + 0.3 * conf
            self._last_seen[track_id] = self._frame_idx
            # L'IA classe les robots de 0 à 4. Les IDs système vont de 1 à 5.
            label[track_id] = int(votes.argmax()) + 1
        pos = {t[0]: (t[4], t[5]) for t in tracks}

        assigned = {}  # robot_id -> track_id
        # 1) Chaque robot garde sa track si elle est visible, porte toujours son nom et reste assez sûre
        for robot_id, track_id in self._owner.items():
            if label.get(track_id) == robot_id and self._conf[track_id] >= self.min_confidence / 2:
                assigned[robot_id] = track_id

        # 2) Robots sans track visible : chercher une track candidate fiable
        used = set(assigned.values())
        for robot_id in sorted(set(label.values()) - set(assigned)):
            candidates = [t for t, r in label.items() if r == robot_id and t not in used
                          and self._hits[t] >= self.min_hits and self._conf[t] >= self.min_confidence]
            last = self._robot_pos.get(robot_id)
            if last and self._frame_idx - last[0] <= self.lost_patience:
                candidates = [t for t in candidates
                              if np.hypot(pos[t][0] - last[1], pos[t][1] - last[2]) <= self.max_jump]
            if candidates:
                # La track la plus ancienne (vue le plus souvent) est la plus fiable
                track_id = max(candidates, key=lambda t: (self._hits[t], self._conf[t]))
                assigned[robot_id] = track_id
                used.add(track_id)

        for robot_id, track_id in assigned.items():
            self._owner[robot_id] = track_id
            self._robot_pos[robot_id] = (self._frame_idx, *pos[track_id])

        # Oublier les tracks disparues depuis longtemps
        for track_id in [t for t, f in self._last_seen.items() if self._frame_idx - f > 300]:
            for d in (self._votes, self._hits, self._conf, self._last_seen):
                d.pop(track_id, None)
        return assigned

    def _draw(self, frame: np.ndarray, tracks, assigned: dict) -> np.ndarray:
        """Dessine les robots retenus (vert, avec leur nom) et les boxes ignorées (gris)."""
        img = frame.copy()
        robot_of = {t: r for r, t in assigned.items()}
        for track_id, cls, conf, (x1, y1, x2, y2), _, _ in tracks:
            p1, p2 = (int(x1), int(y1)), (int(x2), int(y2))
            if track_id in robot_of:
                name = self.model.names[robot_of[track_id] - 1]
                cv2.rectangle(img, p1, p2, (0, 200, 0), 3)
                cv2.putText(img, f"{name} {conf:.2f}", (p1[0], p1[1] - 8),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 200, 0), 2)
            else:
                cv2.rectangle(img, p1, p2, (160, 160, 160), 1)
        return img
