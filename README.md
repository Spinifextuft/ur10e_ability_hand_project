# Symulacja ramienia UR10e z dłonią robotyczną PSYONIC Ability Hand w zadaniu manipulacji szczypcami

<div align="center">
  <video src="ur10e_ability_hand_description/videos/trajectory_pov1.mp4" width="1000" controls></video>
  <br>
  <video src="ur10e_ability_hand_description/videos/trajectory_pov2.mp4" width="1000" controls></video>
</div>

## Opis Projektu
Projekt przedstawia integrację sześcioosiowego ramienia robotycznego Universal Robots UR10e z wielopalcową dłonią Psyonic Ability Hand. Całość jest symulowana w środowisku NVIDIA Isaac Sim i sterowana przy użyciu frameworka ROS 2 oraz MoveIt 2. 

Struktura repozytorium opiera się na dwóch głównych pakietach:
1. **ur10e_ability_hand_description** - pakiet autorski zawierający definicje sprzętowe, skrypty sterujące w C++, pliki startowe oraz zasoby do symulacji.
2. **ur10e_ability_hand_moveit_config** - pakiet konfiguracyjny MoveIt wygenerowany za pomocą Setup Assistanta, uzupełniony o własne modyfikacje i pliki startowe.

## Wymagania
Do poprawnego działania projektu wymagane są:
* ROS 2 Jazzy
* MoveIt 2
* NVIDIA Isaac Sim
* **topic_based_ros2_control** - kluczowa zależność umożliwiająca komunikację kontrolerów sprzętowych ROS 2 z symulatorem Isaac Sim poprzez topic'i.

### Instalacja topic_based_ros2_control
Przed kompilacją projektu należy pobrać i zainstalować pakiet sprzętowy do komunikacji z symulatorem. W terminalu wykonaj następujące kroki:

```bash
cd ~/ros2_ws/src
git clone [https://github.com/PickNikRobotics/topic_based_ros2_control.git](https://github.com/PickNikRobotics/topic_based_ros2_control.git)
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select topic_based_ros2_control
source install/setup.bash

```

## Struktura i Zawartość

### Węzły wykonawcze (C++)

Autorskie skrypty znajdujące się w `ur10e_ability_hand_description/src`:

* **trajectory_control_node** - główny skrypt wykonujący złożoną trajektorię typu Pick & Place, opartą na predefiniowanych pozycjach z pliku SRDF.
* **move_to_config** - narzędzie do sterowania robotem z poziomu terminala, pozwalające na dojazd do nazwanych pozycji z SRDF lub podanie sześciu kątów w stopniach/radianach.
* **joint_state_reader** - skrypt pomocniczy odczytujący aktualne stany stawów z Isaac Sim i drukujący je w terminalu w formacie gotowym do skopiowania do kodu C++ lub SRDF.

### Pliki Launch

* `trajectory_control.launch.py` (w paczce description) - uruchamia węzeł z główną trajektorią.
* `headless_control.launch.py` (w paczce config) - autorski plik uruchamiający pełny serwer MoveIt (w tym controller_manager i węzły stanu robota) bez obciążającego interfejsu graficznego RViz.

### Zasoby dodatkowe 

Pakiet description zawiera również niezbędne zasoby wizualne i konfiguracyjne:

* **Meshe:** Pliki wizualne i kolizyjne ramienia UR10e, dłoni Ability Hand oraz obiektów manipulowanych (np. narzędzia medyczne - forceps).
* **URDF / Xacro:** Definicje struktury kinematycznej całego zestawu.
* **Isaac Sim (.usd):** Gotowe sceny symulacyjne do otwarcia w programie (m.in. `ur10e_ability_hand_isaac_scene.usd`).
* **Nagrania:** Zarchiwizowane pliki wideo prezentujące poprawne działanie systemu.

## Instrukcja Uruchomienia przykładowej trajektorii

Aby uruchomić symulację i wykonać trajektorię, postępuj zgodnie z poniższymi krokami:

1. Przejdź do swojej przestrzeni roboczej ROS 2 i zbuduj pakiety:
```bash
cd ~/ros2_ws
colcon build --packages-up-to ur10e_ability_hand_description ur10e_ability_hand_moveit_config

```


2. Załaduj zmienne środowiskowe:
```bash
source install/setup.bash

```


3. Uruchom środowisko NVIDIA Isaac Sim, załaduj scenę `ur10e_ability_hand_isaac_scene.usd`  z folderu `isaac_sim` i wciśnij przycisk **Play** na pasku bocznym, aby uruchomić fizykę oraz zegar symulacji.
4. W otwartym terminalu uruchom serwer MoveIt w trybie headless:
```bash
ros2 launch ur10e_ability_hand_moveit_config headless_control.launch.py

```


5. Otwórz nową kartę terminala, załaduj środowisko (`source install/setup.bash`) i uruchom plik wykonujący trajektorię (kluczowe jest poczekanie na pełne uruchomienie serwera MoveIt z poprzedniego kroku):
```bash
ros2 launch ur10e_ability_hand_description trajectory_control.launch.py

```

```



