# Attaching an ESP32-S3 CAM Dev Kit to the XRP

I bought my breakout board from https://www.amazon.com/dp/B0H36Q6VQ7. It
was built by NullLab, who link users to https://github.com/nulllaborg/esp32s3-cam

![Image of my XRP](IMG_2306.jpg)

These are different than the exact models discussed in Team 714's videos (https://www.youtube.com/watch?v=RItXN6ept6Q and https://www.youtube.com/watch?v=YXhtoQTlq6U&t). But the setup was relatively straightforward so I documented it all below. I also designed my own holder for this board, which requires a number of 3-mm screws and 3-mm heat-set threaded inserts. The print is included in this repo as xrp_camera_mount.stl, and the inserts are [this type](https://www.amazon.com/ruthex-M3-Threaded-Inserts-RX-M3x5-7/dp/B08BCRZZS3). 

## How I set it up.

### Step 1: Attach the board to your home wifi so you can verify it works

Plug your ESP32 board into your computer via USB and verify it gets power.

Download the arduino example at https://github.com/nulllaborg/esp32s3-cam/releases/download/V0.0.1/CameraWebServer.zip

Unpack to CameraWebServer/
```
CameraWebServer.ino     camera_index.h          ci.json
app_httpd.cpp           camera_pins.h           partitions.csv
```

I changed the folder name to `CameraWebUser` and the arduino filename to
`CameraWebUser.ino` because this sketch is just allowing my board to connect
to my wifi, it isn't allowing my board to **be** a wifi server of its own. 

Launch Arduino and open CameraWebUser.ino. Change the lines with wifi credentials

const car *ssid = "your-home-wifi";
const car *password = "your-wifi-password";

You can't compile until you download the right headers in Arduino

1. Add the eSP32 Board Manager URL
  1. Open the Arduino IDE and go to File > Preferences (or Arduino IDE > Settings on macOS).
  2. Find the Additional boards manager URLs field.
  3. Paste the official Espressif index URL: https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json
  4. Click OK
2. Install the ESPY2 Board Package:
  1. Open the Boards Manager via Tools > Board > Boards Manager (or click the board icon on the left sidebar).
  2. Search for esp32.
  3. Find esp32 by Espressif Systems and click Install.
3. Go to tools and select ESP32S3 Dev Module as the board from "ESP32 Boards". Then click Tools again and a huge list is shown. Be sure to set:
  1. USB CDC On Boot: Enabled
  2. Flash Size: 8 MB (64 Mb)
  3. Partition Scheme: 8M with spiffs (3 MB APP/1.5MB SPIFFS)
  4. PSRAM: OPI PSRAM
  5. Upload Mode: URART0/Hardware CDC
  6. USB Mode: Hardware CDC and JTAG
4. In Arduino sketch page, click Verify then Upload (assuming no errors)
5. In Arduino under Tools, open the Serial Monitor. You should see something like this if everything worked:
```
09:52:17.847 -> cam setup
09:52:17.847 -> 
09:52:17.847 -> esp_camera_init
09:52:17.847 -> esp_camera_init ok
09:52:17.847 -> wifi connect start
09:52:17.847 -> WiFi connecting.....
09:52:17.847 -> WiFi connected
09:52:17.847 -> Camera Ready! Use 'http://10.0.1.30' to connect

Try connecting on that URL in a browser. 
Huzzah! It works!! 

### Step 2: Turn the board into a wifi server

Copy the folder `CameraWebUser` to `CameraWebServer` and rename
`CameraWebUser.ino` to `CameraWebServer.ino`. In the
`CameraWebServer.ino` change the ssid and password to something unique
for your robot camera and add the next lines:

```
const car *ssid = "<give_the_board_a_name>";
const car *password = "xrp-wpilib";
IPAddress cameraIP(192, 168, 42, 21);
IPAddress subnetMask(255, 255, 255, 0);
bool wifiStarted = false; // this variable will be set =true, if WiFi starts with addresses above
```

Then change the line
```
  camera_config_t config;
```
to
```
  camera_config_t config = {};
  pinMode(STATUS_LED_PIN, OUTPUT);
  digitalWrite(STATUS_LED_PIN, LOW);
```

Comment or delete everything from
```
   Serial.println("wifi connect start");
   WiFi.begin(ssid, password);
   .
   .
   .
   Serial.print(WiFi.localIP());
   Serial.println("' to connect");
```

and add this text verbatum:
```
  // Register before starting the access point so we catch the first DHCP lease.
  WiFi.onEvent(
    [](WiFiEvent_t, WiFiEventInfo_t info) {
      Serial.print("Assigned client IP: ");
      Serial.println(IPAddress(info.wifi_ap_staipassigned.ip.addr));
    },
    ARDUINO_EVENT_WIFI_AP_STAIPASSIGNED
  );

  bool accessPointWasSetup = WiFi.softAPConfig(cameraIP, cameraIP, subnetMask);
  bool accessPointStarted = WiFi.softAP(ssid, password);

  if (accessPointWasSetup && accessPointStarted) {
    startCameraServer();
    wifiStarted = true;

    Serial.print("Camera Ready! Use 'http://");
    Serial.print(WiFi.softAPIP()); // we have to use the address of the soft access point
    Serial.println("' to connect. Add ':81/stream' for video stream URL.");
    pinMode(LED_BUILTIN, OUTPUT); // prepare to blink the built-in orange LED, so everyone knows the wifi access point is up
  }
  else if (!accessPointWasSetup) {
    Serial.println("ERROR: WiFi.softAPConfig() failed");
  }
  else if (!accessPointStarted) {
    Serial.println("ERROR: WiFi.softAP() failed");
  }
```

That creates a web server for you login to. Finally, let's make an LED
give us status output:
* dark if things aren't working
* blinking slowly if the web server is up and running
* solid if someone logs into the web server.

To do that, I replaced the `loop()` function with
```
void loop() {
  if (!wifiStarted) {
    delay(750);
    return;
  }

  // A station is a device that joined Wi-Fi, even if it never opens the camera page.
  bool clientConnected = WiFi.softAPgetStationNum() > 0;
  bool blinkOn = millis() % 1500 < 750;
  digitalWrite(STATUS_LED_PIN, (clientConnected || blinkOn) ? HIGH : LOW);
  delay(50);
}```

Repeat the steps to set all the tools, then verify and upload. If it
works, you should receve this data on the Serial Monitor:
```
esp_camera_init ok

Camera Ready! Use 'http://192.168.42.21' to connect. Add ':81/stream' for video stream URL.
```

Keep watching the serial monitor, and change your wifi to the ESP32 board.
After you enter the password, you should see something like
```
11:19:28.075 -> Assigned client IP: 192.168.42.22
```
which tells you the IP address that it gave your laptop. Also the status
led should be blinking once. Don't unplug the ESP32 from the USB port
on your laptop, and don't close Arduino or the serial monitor
yet, ok? 

Go to the http://192.168.42.21 to change the camera settings. Go to
http:\\192.168.42.21:81/stream to stream your video to your screen!

### Step 3: Now we need to teach the Raspberry Pi to use the ESPY32's WiFi

1. Turn on the XRP robot and attach to it's wifi. Mine is the totally
unmemorable network name "XRP-b9e7-4d2d". 
2. In a web browser, open http://192.168.42.1:5000/ and you should see something like this:
```
XRP Configuration
Edit the JSON below as necessary

Configuration JSON
{
    "configVersion": 1,
    "network": {
        "defaultAP": {
            "ssid": "XRP-b9e7-4d2d",
            "password": "xrp-wpilib"
        },
        "networkList": [
            {
                "ssid": "Test Network",
                "password": "Test Password"
            }
        ],
        "mode": "AP"
    }
}
```
3. You could change your XRP's wifi ssid in that line `defaultAP` but that's
not the point of this exercise. Instead, edit `ssid` and `password` under `networkList` to be those of your ESP32 board that you set up in Step 2. Then, at
the bottom of the json text, change the `mode` from "AP" to "STA". Click "SAVE" at the bottom of the webpage. 

4. Your XRP will now be able to connect to the ESP32's wifi, however you will
may be able to control the XRP yet. In the first lesson, we hard-coded the
robot's IP address into the code:
```
# If your XRP isn't at the default address, set that here
os.environ["HALSIMXRP_HOST"] = "192.168.42.1"
os.environ["HALSIMXRP_PORT"] = "3540"
```
When your XRP robot logs into the ESP32's wifi, it will now be getting
a new IP address that probably isn't 192.168.42.1.  Gene Panov wrote a
clever method to try to guess at the right IP address on the fly, which
he puts at the top of his robot.py file before defining `MyRobot`:
```
NO_ROBOT = os.getenv("XRP3_NO_ROBOT", "0") != "0"
NO_CAMERA = os.getenv("XRP3_NO_CAMERA", "0") != "0"

def find_xrp_ip_address(attempts=3):
    if NO_ROBOT:
        return ""

    import requests

    for attempt in range(attempts):
        for ip in [
            "192.168.42.1",
            "192.168.42.22",
            "192.168.42.23",
            "192.168.42.24",
            "192.168.42.25",
            "192.168.42.25",
        ]:
            try:
                r = requests.get(f'http://{ip}:5000', timeout=3)
                r.raise_for_status()  # Raises a HTTPError if the status is 4xx, 5xxx
                return ip
            except (requests.exceptions.ConnectionError, requests.exceptions.Timeout) as e:
                print(f"Robot not available to connect at {ip}: {e}")

    raise Exception("Cannot find an XRP robot at any IP addresses tried. Are we connected to the right WiFi network?")


# If your XRP isn't at the default port, set that here
os.environ["HALSIMXRP_PORT"] = "3540"
os.environ["HALSIMXRP_HOST"] = find_xrp_ip_address()
```

I put those lines into all the lessons after Lesson01, so that you
should be able to use any of them with the ESP32 camera running the
wifi right now. Go ahead and go into any one of those lessons, and try
enabling the robot.  If it works, you're done!!  However, there is an
outside chance that the ESP32 board will give an IP that is not in
this range. If that happens, I've given you a clever way to solve it.
If your ESP32 camera is still attached to
your laptop via USB and the Arduino serial monitor is still open, turn off/on
your XRP and watch the serial monitor. It should tell you when your XRP
connects to its wifi with a message like
```
11:19:28.075 -> Assigned client IP: 192.168.42.22
```
That is your new IP address to put into the `robot.py` files in place
of the default value of 192.168.42.1 that we were using before. Just edit the
list of IP addresses in the robot.py file you want to run and add the
address of your XRP. Then run `python -m robotpy sim --xrp` and
everything should work. 

# Power

You might notice that on my robot, the camera board is not connected to an
external battery via USB like they are on Team 714's. My robot is also a lot
smaller than the standard size. That's because I found a mini-chassis that
holds 2S Li-Ion battery packs. I had to do some
soldering, to attach pin-outs to the 5V and Ground pins on the ESP32 board,
and also solder a barrel jack to a T- (or Deans) connector to attach
to the battery. Then I just ran a black and white wire from the ESP32 board
to the 5V and Ground pins on one of the unused servo ports on the Raspberry
Pi board.  I did
all that because I wanted one power source for everything.

I've hacked the original-sized chassis to hold a wide variety of
batteries, including these same cells. This new battery setup should
also allow the use of a 7.4V LiPo battery pack, or a conventional
holder of two 3.7-V Li-Ion cells.  I'm still working on a variety of
battery adapters and holding clips for all these options on the
full-sized chassis. Then I will post the chassis and adapters here and
probably on printables.