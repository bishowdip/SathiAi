# TX2 ma robot ko program halne tarika

Yo guide hamro TX2 ko lagi ho: JetPack 4.3, Ubuntu 18.04, Docker 18.09.7, 18 GB khali.

**Step 1, Step 2, Step 2b ra Step 2c hamro asli TX2 ma chaleko chha (28 December 2026).** Asli ESP32 ra motor sanga ahile samma test bhayeko chhaina. Kunai step ma arkai kura dekhiyo bhane tyahi rokinuhos ra screen ko photo pathaunuhos.

## Pahila yo padhnuhos

- TX2 lai **reflash garnu pardaina**. Docker update garnu pani pardaina. Tapai ko file kehi metindaina.
- `sudo apt upgrade` **nagarnuhos**. Ubuntu le "20.04 ma upgrade" sodhyo bhane **Don't Upgrade** thichnuhos. Yesle TX2 bigrina sakchha.
- Step 1 dekhi 3 samma motor ra battery chahidaina. TX2 aafnai adapter ma chalcha.

## Step 1. Code TX2 ma lyaune

TX2 lai internet ma jodnuhos. Terminal kholera ek ek line garera chalaunuhos:

```
sudo apt update
sudo apt install git curl
git clone -b bishowdip https://github.com/bishowdip/SathiAi.git
cd SathiAi/esp32-tx2/tx2
```

## Step 2. Install (ek choti matra)

```
./robot.sh install
```

Yesle sathi ko password sodhna sakchha. Type garda password dekhindaina, tyo thik ho.
Internet ko speed anusar 20 minute dekhi 1 ghanta lagna sakchha. Kareeb 2 GB thau linchha.

- Suru ma **`Yes, it runs.`** dekhinu parchha. Yo sabai bhanda mukhya check ho: ROS 2 yo TX2 ma chalchha ki chaldaina.
- `STOP: ROS 2 Humble does not run here` aayo bhane photo pathaunuhos. Aru kehi nagarnuhos.
- Internet katiyo bhane tyahi command feri chalaunuhos.
- Antya ma `Ready.` dekhinchha.

## Step 2b. Lidar matra herne

RPLIDAR lai TX2 ko USB ma lagaunuhos. ESP32 chahidaina.

```
./robot.sh lidar
```

Dekhieko link browser ma kholnuhos. Nilo thopla le kotha ko bhitta dekhauchha. Banda garna **Ctrl+C** thichnuhos.

## Step 2c. Camera herne

TX2 ko board ma aafnai sano camera chha. Aru kehi jodnu pardaina.

```
./robot.sh camera
```

Dekhieko link browser ma kholnuhos, ani camera ko agadi ubhinuhos: tapai ko waripari suntala rang ko box dekhinchha. Lidar pani jodeko chha bhane kati meter tadha ho, tyo pani lekhchha. Banda garna **Ctrl+C** thichnuhos.

- Photo kahi pani save hudaina. Tara link hune jasle pani camera herna sakchha, tesaile link aru lai nadinuhos.
- Picture ulto chha bhane `~/sathi/robot.yaml` ma `camera_upside_down: true` lekhnuhos.

## Step 3. ESP32 lai TX2 sanga jodne

1. Pahila **laptop** bata ESP32 ma program halnuhos. Tarika [README ko Step 1](README.md#step-1-esp32-alone-on-your-laptop) ma chha.
2. ESP32 ko USB cable laptop bata nikalera TX2 ma lagaunuhos.
3. TX2 ma chalaunuhos:

```
./robot.sh esp32
```

4. `motors: ok` dekhinchha. **w** key thichi rakhnuhos: ESP32 ko nilo batti balchha. Chhodnuhos: batti nibhchha.
5. **q** thichera banda garnuhos.

**Aaja yeti gare pugchha.** Tala ko steps robot ko frame, motor ra sensor jodisake pachhi matra.

## Step 4. Robot napne

Tape le napera yo file ma number lekhnuhos (meter ma, jastai 55 cm = `0.55`):

```
nano ~/sathi/robot.yaml
```

Lekhisakepachhi **Ctrl+O**, **Enter**, ani **Ctrl+X**.

ESP32 ko `config.h` ma pani 3 ota number chha: `WHEEL_DIAMETER`, `WHEELS_APART`, `COUNTS_PER_TURN`. Ahile ko number photo hereko andaj matra ho.

## Step 5. Aafai hidnu aghi ke ke jodeko hunu parchha

| Part | `config.h` ma |
| --- | --- |
| Motor driver | `MOTORS` |
| 2 encoder | `HAVE_ENCODERS 1` |
| 3 ultrasonic sensor | `HAVE_SONARS 1` |
| 2 crash sensor | `HAVE_BUMPER 1` |
| 4 infrared sensor | `HAVE_EDGES 1` |
| Box ko servo ra lid switch | `HAVE_BOX 1` |
| RPLIDAR C1 | TX2 ko USB ma |

- Euta jodnuhos, test garnuhos, ani matra arko. Tarika [README ko Step 3 dekhi 5](README.md#step-3-add-one-sensor-at-a-time) ma chha.
- Motor ko pahilo test ma **wheel bhuin bata mathi uthayera** rakhnuhos.
- Robot ma rato emergency button chhaina. Tesaile ek jana sadhai chheu ma hidnuhos, ani motor ko battery turunta chhutauna milne thau ma rakhnuhos.

## Step 6. Naksa banaune (euta thau ko lagi ek choti)

Robot lai ghar (home) ma rakhnuhos. Bhuin ma tape le chinha lagaunuhos: kaha chha, ra kata herdai chha.

```
./robot.sh map
```

| Key | Kaam |
| --- | --- |
| **w** thichi rakhne | Agadi |
| **a**, **d** | Baya, daya ghumne |
| **q**, **e** | Ghumdai agadi |
| Space | Rokne |
| **p** | Yaha kuna wa chowk chha |
| **1** dekhi **9** | Yaha yo number ko dhoka chha |
| **u** | Antim chinha hataune |
| **m** | Save garera sakkine |

- Harek kuna ma **p** thichnuhos. Dui chinha bich robot **sidha** hidchha, tesaile bich ma kehi hunu hudaina.
- Dhoka ko agadi kamti ma 1 meter khali thau hunu parchha.
- Pachhadi gudna mildaina, kinabhane pachhadi crash sensor chhaina.

## Step 7. Order chalaune

Robot lai pheri home ko chinha ma, uhi disha ma rakhnuhos.

```
./robot.sh start
```

Dui ota link dekhinchha. Phone uhi Wi-Fi ma hunu parchha.

- **Order** link: customer ko lagi.
- **Shop** link: tapai ko lagi. Aru lai nadinuhos, yesle robot chalauna milchha.

Rokna: page ko **Stop**, wa TX2 ma `./robot.sh stop`.

**TX2 on garda aafai suru garaune:** ek choti `./robot.sh autostart on` chalaunuhos. Banda garna `./robot.sh autostart off`. Tyaspachhi TX2 sadhai home ko chinha ma, uhi disha ma rakhera matra on garnuhos.

Aaphno Wi-Fi wa phone ko hotspot matra chalaunuhos. Page ma HTTPS chhaina, tesaile public Wi-Fi thik hudaina.

## Kehi bigriyo bhane

| Dekhiyo | Garne |
| --- | --- |
| `No ESP32 found` | ESP32 ko cable hernuhos. Laptop ko Serial Monitor banda chha? |
| `For the lidar there should be one more port` | RPLIDAR ko USB hernuhos |
| `no data from left, front, right` | `HAVE_SONARS` 0 chha, wa ultrasonic ko taar khukulo chha |
| `no data from lidar` | RPLIDAR ghumdai chha? USB hernuhos |
| `the wheels are stuck` | Wheel ma kehi atkeko chha? Encoder ko taar thik chha? Ani page ma **Go on** |
| Robot thau birsiyo | `./robot.sh stop`, home ma rakhera pheri `./robot.sh start` |
| Aru jesukai | `./robot.sh log` ko photo pathaunuhos |

Naya code lyauna: `./robot.sh stop`, ani `git pull`. Tapai ko naksa ra nap `~/sathi` ma chha, tyo metindaina.

## Yo robot le ahile ke gardaina

- Camera le agadi matra herchha, ra kahile kahi manchhe nadekhna pani sakchha. Tesaile robot lai manchhe bhako thau ma eklai nachhodnuhos.
- Sadak (road crossing) par gardaina. Bhitra ko koridor ma matra chalaunuhos.
