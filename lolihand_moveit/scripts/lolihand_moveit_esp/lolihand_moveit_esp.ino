#include <WiFi.h>
#include <ArduinoJson.h>

char *SSID = "tomoemoon";
const char *PASSWORD = "hinge01001";
const char *HOST = "10.42.0.1";
const int PORT = 8000;

WiFiClient client;

StaticJsonDocument<512> doc;

#define ID1 0x1
#define ID2 0x2
#define ID3 0x3
#define ID4 0x4
#define ID5 0x5
#define PULSE_VELOCITY 1000  // pulse/sec ※0〜240°→0〜1000 4.166...[pulse/deg]

#define LOBOT_SERVO_FRAME_HEADER 0x55
#define CMD_SERVO_MOVE 0x03
#define SERVO_POS_READ 0x15
#define LOBOT_SERVO_MOVE_TIME_WRITE 1

#define GET_LOW_BYTE(A) (uint8_t)((A))
#define GET_HIGH_BYTE(A) (uint8_t)((A) >> 8)
#define BYTE_TO_HW(A, B) ((((uint16_t)(A)) << 8) | (uint8_t)(B))

#define DEBUG 0

// ===サーボライブラリ==================================================================================================================================================

// サーボ動作
void ServoMove(HardwareSerial &SerialX, uint8_t id, int16_t position, uint16_t time) {
  byte buf[10];

  if (position < 0) {
    position = 0;
  } else if (position > 1000) {
    position = 1000;
  }

  buf[0] = buf[1] = LOBOT_SERVO_FRAME_HEADER;
  buf[2] = 8;
  buf[3] = CMD_SERVO_MOVE;
  buf[4] = 1;
  buf[5] = GET_LOW_BYTE(time);
  buf[6] = GET_HIGH_BYTE(time);
  buf[7] = id;
  buf[8] = GET_LOW_BYTE(position);
  buf[9] = GET_HIGH_BYTE(position);

  SerialX.write(buf, 10);
}

// 返り値確認
int ServoReceiveHandle(HardwareSerial &SerialX, byte *ret) {
  bool frameStarted = false;
  bool receiveFinished = false;
  byte frameCount = 0;
  byte dataCount = 0;
  byte dataLength = 2;
  byte rxBuf;
  byte recvBuf[32];
  byte i;

  // シリアル値の読み取り・処理
  while (SerialX.available()) {
    rxBuf = SerialX.read();
    delayMicroseconds(100);

    // frame headerの処理
    if (!frameStarted) {
      if (rxBuf == LOBOT_SERVO_FRAME_HEADER) {
        frameCount++;

        if (frameCount == 2) {
          frameStarted = true;
          dataCount = 1;
          frameCount = 0;
#if DEBUG
          client.println("== Frame Started ==");
#endif
        }

      } else {
        frameStarted = false;
        dataCount = 0;
        frameCount = 0;
      }
    }

    if (frameStarted) {
      recvBuf[dataCount] = (uint8_t)rxBuf;

      if (dataCount == 2) {
        dataLength = recvBuf[dataCount];
#if DEBUG
        String message = "Data Length: " + String(dataLength);
        client.println(message);
#endif
      }

#if DEBUG
      String message = "Data Received: " + String(dataCount) + " -> " + String(recvBuf[dataCount]);
      client.println(message);
#endif
      dataCount++;

      if (dataCount == dataLength + 2) {
        frameStarted = false;
        memcpy(ret, recvBuf, dataLength + 2);

        return 1;
      }
    }
  }
}

// モータ回転角読み取り
int ServoReadPosition(HardwareSerial &SerialX, uint8_t id) {
  int count = 10000;
  int ret;

  byte buf[6];
  buf[0] = buf[1] = LOBOT_SERVO_FRAME_HEADER;
  buf[2] = 0x4;
  buf[3] = SERVO_POS_READ;
  buf[4] = 0x1;
  buf[5] = id;

  while (SerialX.available()) {
    SerialX.read();
  }

  delay(10);
  SerialX.write(buf, 6);

#if DEBUG
  client.println("SERVO POS READ");
#endif

  while (!SerialX.available()) {
    count -= 1;
    if (count < 0) {
      client.println("==Data NOT Recieved Type-COUNT==");
      return -2048;
    }
  }

  delay(10);

#if DEBUG
  client.println("Handle Checking…");
#endif

  if (ServoReceiveHandle(SerialX, buf) > 0) {
    ret = (int16_t)BYTE_TO_HW(buf[7], buf[6]);

#if DEBUG
    String message = "Original Recv Data: " + String(buf[7]) + " " + String(buf[6]);
    client.println(message);
#endif

  } else {
    client.println("==Data NOT Recieved Type-Handle==");
    ret = -2048;
  }

  return ret;
}

// =================================================================================================================================================================
// Wifi接続
void Wifi_connect() {
  WiFi.begin(SSID, PASSWORD);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
  }
}

// サーバー接続
void Server_connect() {
  while (!client.connect(HOST, PORT)) {
    delay(500);
  }
}

// idチェック
String id2name(int id) {
  String arm_str = "";
  if (id == 1) {
    arm_str = "arm1";
  } else if (id == 2) {
    arm_str = "arm2";
  } else if (id == 3) {
    arm_str = "arm3";
  } else if (id == 4) {
    arm_str = "arm4";
  } else if (id == 5) {
    arm_str = "arm5";
  } else {
    client.println("==ID ERROR!!==");
    return "err";
  }

  return arm_str;
}

// サーボモータ角度制御
void Servo_Control(int id, int position, int time) {
  // 引数チェック
  String arm_str = id2name(id);

  // サーボ動作
  if (!(arm_str == "err")) {
    ServoMove(Serial, id, position, time);
    delay(time);
  } else {
    return;
  }
}

// サーボモータ角度制御(一括)
void Servo_Control_All(int *id, float *position, int *time) {
  int i = 0;
  int maxtime = 0;

  for (i = 0; i < 5; i++) {
    String arm_str = id2name(id[i]);

    // サーボ動作
    if (!(arm_str == "err")) {
#if DEBUG
      String message = arm_str + " move to " + String(position[i]) + " time : " + String(time[i]);
      client.println(message);
#endif
      ServoMove(Serial, id[i], position[i], time[i]);
      if (maxtime < time[i]) {
        maxtime = time[i];
      }
    } else {
      return;
    }
  }
  delay(maxtime);
}

// サーボ角取得・表示
void Read_Position(int id) {
  int16_t position = ServoReadPosition(Serial, id);
  String arm_str = id2name(id);
  String message = arm_str + " position = " + String(position);
  client.println(message);
}

void Read_Position_All() {
  int16_t position[5];
  StaticJsonDocument<200> json;
  JsonArray data = json.createNestedArray("position");

  for (int i = 0; i < 5; i++) {
    data.add(ServoReadPosition(Serial, i + 1));
  }
  
  char jsonBuffer[512];
  serializeJson(json, jsonBuffer);
  
  client.println(jsonBuffer);
}

void rbpos() {
  int id[5];
  float position[5];
  int time[5];
  float RobotPosition[3][5];

  // json処理
  String robot_pos_json = client.readStringUntil('\n');

  DeserializationError error = deserializeJson(doc, robot_pos_json);
  if (error) {
    client.println("== deserializeJson() ERROR ==");
    return;
  }

  JsonArray array2D = doc.as<JsonArray>();

  int i = 0;
  for (JsonArray row : array2D) {
    int j = 0;
    for (float value : row) {
      RobotPosition[i][j] = value;
      j++;
    }
    i++;
  }

  for (i = 0; i < 5; i++) {
    id[i] = (int)RobotPosition[0][i];
    position[i] = RobotPosition[1][i];
    time[i] = (int)RobotPosition[2][i];
  }

#if DEBUG
  client.println("Recieve Data:");
  client.println("id: " + String(id[0]) + " " + String(id[1]) + " " + String(id[2]) + " " + String(id[3]) + " " + String(id[4]));
  client.println("position: " + String(position[0]) + " " + String(position[1]) + " " + String(position[2]) + " " + String(position[3]) + " " + String(position[4]));
  client.println("time: " + String(time[0]) + " " + String(time[1]) + " " + String(time[2]) + " " + String(time[3]) + " " + String(time[4]));
#endif

  // サーボ動作
  Servo_Control_All(id, position, time);
}

void json_message(String message){
  StaticJsonDocument<200> json;
  JsonArray data = json.createNestedArray("message");
  data.add(message);
  
  char jsonBuffer[512];
  serializeJson(json, jsonBuffer);
  
  client.println(jsonBuffer);
}

// ==========================================================================================================================================================================================================================================

void setup() {
  Serial.begin(9600);
  while (!Serial) {
  }

  Wifi_connect();
  Server_connect();
  json_message("Test Data from ESP32");

#if DEBUG
  Servo_Control(ID1, 500, 500 * 1000 / PULSE_VELOCITY);
  Read_Position(ID1);
  delay(500);
#endif
}

void loop() {
  if (client.connected()) {
    Read_Position_All();

    // サーバからデータを受信
    if (client.available() > 0) {
      String message_mode = client.readStringUntil('\n');

      if (message_mode == "MESSAGE") {
        String serverMessage = client.readStringUntil('\n');
        
        json_message("Hello from ESP32");
      }

      if (message_mode == "RBPOS") {
        rbpos();
      }
    }
    delay(1);
  } else {
    json_message("Server Disconnected");
    delay(1000);
    Wifi_connect();
    Server_connect();
  }
}