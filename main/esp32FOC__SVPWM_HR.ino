
#include "DengFOC.h"

#include "OneButton.h"

int count = 0;
extern float M0_target;
// Setup a new OneButton on pin PIN_INPUT2.
OneButton button1(4, true, false);
// Setup a new OneButton on pin PIN_INPUT2.
OneButton button2(21, true, false);

// 演示状态机变量
enum DemoState {
  DEMO_INIT_WAIT,       // 0: 初始等待3秒
  DEMO_MOVE_TO_NEG2000, // 1: 运行到-2000
  DEMO_WAIT_NEG2000,     // 2: 等待-2000完成后停止
  DEMO_MOVE_TO_POS2000,  // 3: 运行到2000
  DEMO_WAIT_POS2000,     // 4: 等待2000完成后停止
  DEMO_COMPLETE          // 5: 演示完成，停止电机
};

DemoState demoState = DEMO_INIT_WAIT;
unsigned long demoStartTime = 0;
unsigned long stateStartTime = 0;
int cycleCount = 0;
bool demoStarted = false;

void setup()
{

  Serial.begin(115200);
  DFOC_Vbus(24); // 设定驱动器供电电压
  //DFOC_hardwareSelfCheck(); 
  DFOC_enable(); // 。。。

  DFOC_M0_alignSensor(5, 1); //(电机极对数,传感器方向)

  DFOC_M0_SET_ANGLE_PID(1, 0, 0.0, 100000, 200);
  DFOC_M0_SET_VEL_PID(0.01, 0.01, 0, 1000, 1.0);
  // DFOC_M0_SET_CURRENT_PID(0.05, 10, 0, 100000);//3810
  DFOC_M0_SET_CURRENT_PID(1, 100, 0, 100000);//3816
  // DFOC_M0_SET_CURRENT_PID(1, 100, 0, 100000);//3517
  // DFOC_M0_set_Velocity_Angle(serial_motor_target());

  // DFOC_M0_SET_VEL_PID(0.01, 0.01, 0.001, 100000, 1.5);
  // DFOC_M0_SET_CURRENT_PID(3, 200, 0, 100000);
  // 
  setRunMode(2);
  //
  M0_target = 0;
  demoStartTime = millis(); // 记录启动时间
  // button_event_init();
}

void loop()
{
  runFOC();

  // 处理串口命令并执行控制
  processSerialCommand();

  count++;
  if (count > 200)
  {
    count = 0;
    // Serial.printf("%f\n", DFOC_M0_Current());
    // 相电流值
  Serial.printf("%f,%f,%f,%f\n", DFOC_M0_Current(), DFOC_M0_Angle(), DFOC_M0_Velocity(), M0_target);
    // Serial.printf("%f,%f,%f\n", DFOC_M0_Angle(), S0_electricalAngle(),S1_electricalAngle());
    // Serial.printf("%f,%f,%f\n", DFOC_M0_Current(), DFOC_M1_Current(),serial_motor_target());
  }

  //demo();

  // button1.tick();
  // button2.tick();

  // 接收串口
  //  serialReceiveUserCommand();


}


//等待3秒后进入演示 运行位置-2000 运行完成后等待1000ms,确保电机停止运行  再运行位置2000 然后等待1000ms,确保电机停止运行 要循环2次  2次后退出循环 完全停止电机
void demo() {
  // 演示状态机
  if (!demoStarted) {
    // 等待3秒后开始演示
    if (millis() - demoStartTime >= 3000) {
      demoStarted = true;
      demoState = DEMO_MOVE_TO_NEG2000;
      stateStartTime = millis();
      cycleCount = 0;
      Serial.println("\n=== 演示开始 ===");
      Serial.println("第1次循环: 运行到 -500");
      M0_target = -500;
    }
  } else {
    // 演示运行中
    switch (demoState) {
      case DEMO_MOVE_TO_NEG2000:
        // 检查是否真正到达目标位置（位置误差<5 且 速度接近0）
        if (abs(DFOC_M0_Angle() - M0_target) < 5.0 && abs(DFOC_M0_Velocity()) < 5.0) {
          demoState = DEMO_WAIT_NEG2000;
          stateStartTime = millis();
          Serial.println("到达 -500，等待1秒...");
        }
        break;

      case DEMO_WAIT_NEG2000:
        // 等待1000ms确保电机稳定停在目标位置
        if (millis() - stateStartTime >= 1000) {
          demoState = DEMO_MOVE_TO_POS2000;
          stateStartTime = millis();
          Serial.println("等待完成，运行到 500");
          M0_target = 500;
        }
        break;

      case DEMO_MOVE_TO_POS2000:
        // 检查是否真正到达目标位置
        if (abs(DFOC_M0_Angle() - M0_target) < 5.0 && abs(DFOC_M0_Velocity()) < 5.0) {
          demoState = DEMO_WAIT_POS2000;
          stateStartTime = millis();
          Serial.println("到达 500，等待1秒...");
        }
        break;

      case DEMO_WAIT_POS2000:
        // 等待1000ms确保电机稳定停在目标位置
        if (millis() - stateStartTime >= 1000) {
          cycleCount++;
          if (cycleCount >= 2) {
            // 完成2次循环，退出
            demoState = DEMO_COMPLETE;
            Serial.println("=== 2次循环完成，停止电机 ===");
            M0_target = 0;
            DFOC_M0_setTorque(0); // 立即停止电机
          } else {
            // 开始下一次循环
            demoState = DEMO_MOVE_TO_NEG2000;
            stateStartTime = millis();
            Serial.printf("第%d次循环: 运行到 -500\n", cycleCount + 1);
            M0_target = -500;
          }
        }
        break;

      case DEMO_COMPLETE:
        // 演示完成，保持停止状态
        break;

      default:
        break;
    }
  }
}
// 按键事件初始化
void button_event_init()
{
  button1.reset();              // 清除一下按钮状态机的状态
  button1.setDebounceTicks(80); // 设置消抖时长为80毫秒,默认值为：50毫秒
  button1.setClickTicks(500);   // 设置单击时长为500毫秒,默认值为：400毫秒
  button1.setPressTicks(1000);  // 设置长按时长为1000毫秒,默认值为：800毫秒
  button2.reset();              // 清除一下按钮状态机的状态
  button2.setDebounceTicks(80); // 设置消抖时长为80毫秒,默认值为：50毫秒
  button2.setClickTicks(500);   // 设置单击时长为500毫秒,默认值为：400毫秒
  button2.setPressTicks(1000);  // 设置长按时长为1000毫秒,默认值为：800毫秒

  button1.attachClick(click1);
  button1.attachDoubleClick(doubleclick1);
  button1.attachLongPressStart(longPressStart1);
  button1.attachLongPressStop(longPressStop1);
  // button1.attachDuringLongPress(longPress1);

  // link the button 2 functions.
  button2.attachClick(click2);
  button2.attachDoubleClick(doubleclick2);
  button2.attachLongPressStart(longPressStart2);
  button2.attachLongPressStop(longPressStop2);
  // button2.attachDuringLongPress(longPress2);
}


void click1()
{
  Serial.println("Button 1 click.");
  // 切换到速度模式，设置目标速度为200
  setRunMode(1); // MODE_VELOCITY = 1
  M0_target = 200;
} // click1


// This function will be called when the button1 was pressed 2 times in a short timeframe.
void doubleclick1()
{
  Serial.println("Button 1 doubleclick.");

  setRunMode(1); // MODE_VELOCITY = 1
  M0_target = -200;
} // doubleclick1


// This function will be called once, when the button1 is pressed for a long time.
void longPressStart1()
{

  Serial.println("Button 1 longPress start");
} // longPressStart1


// This function will be called often, while the button1 is pressed for a long time.
void longPress1()
{
  Serial.println("Button 1 longPress...");

} // longPress1


// This function will be called once, when the button1 is released after beeing pressed for a long time.
void longPressStop1()
{
  Serial.println("Button 1 longPress stop");
  // 如果当前模式为速度模式，切换到位置模式
  if (getRunMode() == 1)
  {
      // 切换到位置模式，设置目标角度为0
    DFOC_M0_SET_ANGLE_PID(1, 0, 0.0, 100000, 100);
  DFOC_M0_SET_VEL_PID(0.01, 0.01, 0, 1000, 0.5);
  DFOC_M0_SET_CURRENT_PID(1, 100, 0, 100000);
  setRunMode(2); // MODE_ANGLE = 0
  M0_target = 0;
  }
  else
  {
    // 切换到速度模式，设置目标速度为0（停止）
    setRunMode(1); // MODE_VELOCITY = 1

    M0_target = 0;
  } // longPressStop1
}

// ... and the same for button 2:

void click2()
{
  Serial.println("Button 2 click.");
  M0_target = 0;
  DFOC_M0_setTorque(0);
  Serial.println("电机已停止");
} // click2

void doubleclick2()
{
  Serial.println("Button 2 doubleclick.");
    DFOC_M0_SET_VEL_PID(0.01, 0.01, 0.001, 100000, 1.0);
  DFOC_M0_SET_CURRENT_PID(3, 200, 0, 100000);
  

DFOC_disable();

} // doubleclick2


void longPressStart2()
{
  Serial.println("Button 2 longPress start");


} // longPressStart2


void longPress2()
{
  Serial.println("Button 2 longPress...");

} // longPress2

void longPressStop2()
{
  Serial.println("Button 2 longPress stop");
        DFOC_M0_SET_VEL_PID(0.01, 0.01, 0.001, 100000, 1.5);
  DFOC_M0_SET_CURRENT_PID(3, 200, 0, 100000);
  DFOC_enable() ;
} // longPressStop2


// End