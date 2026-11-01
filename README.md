# Aetherius

Swarm of Nemo robots driven by a camera, a dashboard and MQTT.

| Folder | Contents |
| --- | --- |
| [`system/`](system/) | Everything needed to run the swarm: dashboard (`main.py`), simulator, YOLO tracker, MQTT, robot firmware (`MQTT_Async_Nemo_Protected`). See [system/README.md](system/README.md). |
| [`vision_training/`](vision_training/) | Training of the YOLO model that recognizes each robot: scripts, trained models (`models/`) and training runs (`runs/`). See [vision_training/README.md](vision_training/README.md). |

The pictures and the dataset (`vision_training/data/`, about 2 GB) are not in the repository.
