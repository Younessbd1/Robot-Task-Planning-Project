# Installation

## Prérequis

- Ubuntu 24.04 (recommandé)
- ROS 2 Jazzy installé
- Python 3.12
- `colcon` et `rosdep`

## Dépendances système

Exemple pour Jazzy :

```bash
sudo apt update
sudo apt install -y \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-pip \
  ripgrep
```

## Construction du package

Depuis le workspace ROS 2 :

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select pacr_solutions --symlink-install
source install/local_setup.bash
```

## Vérification rapide

```bash
ros2 pkg executables pacr_solutions
```

La commande doit afficher :
- `path_planning`
- `path_following`
- `task_planning`
