#include "ti_msp_dl_config.h" //ti_msp_dl_config.h 是 SysConfig 自动生成的硬件配置头文件,把那个的声明拿到这里来用

/* USER CODE BEGIN Includes */
#include "GYRO.h" //引入陀螺仪模块，让 main.c 可以使用：陀螺仪初始化函数、串口接收函数、Pitch、Roll、Yaw 等姿态数据
#include "sys.h" //引入基础工具模块，可能提供：delay_ms(500);printf(...);以及LED、蜂鸣器等宏定义
#include "Encoder.h" //引入编码器模块，用来读取车轮转速和累计脉冲。
#include "Sensor.h" //引入编码器模块，用来读取车轮转速和累计脉冲。
#include "control.h" //引入控制模块
/* USER CODE END Includes */


/* USER CODE BEGIN PV */
volatile int flag = 1;                                  //flag状态位：0-暂停；1-AB段；2-BC段；3-CD段；4-DA段；
/* flag表示小车当前处于哪个路线阶段
flag = 0：暂停
flag = 1：AB段
flag = 2：BC段
flag = 3：CD段
flag = 4：DA段*/
volatile int mode = 0;                                  //mode状态位：0-暂停；1-模式一... ...；
/*mode 表示当前选择的比赛任务模式
mode = 0：暂停或未选择
mode = 1：模式一
mode = 2：模式二
mode = 3：模式三
mode = 4：模式四
*/
volatile int flag_en = 0;                               //flag_en状态位：0-不使能；1-使能
/*en的意思是enable
flag_en = 0：禁止运行
flag_en = 1：允许运行
注意它不是电源开关，只是程序中的控制开关。
创建控制使能变量，初始为0，因此小车开机后不会立刻运动。
这是一种很重要的安全设计！以后连接电机测试时，也要先把车轮架空。
*/

volatile uint32_t EncoderA_Port, EncoderB_Port;         //编码器端口
volatile int32_t EncoderA_CNT = 0, EncoderB_CNT = 0;    //编码器计数值(CNT是count的意思）
volatile int32_t EncoderA_VEL = 0, EncoderB_VEL = 0;    /*马达速度（VEL是velocity速度），
A是A侧电机速度，B是B侧电机速度；
然后这些速度交给PID去比较目标速度和实际速度来决定增加or减小PWM*/

extern float Pitch, Roll, Yaw;                          /*姿态角,
分别是俯向角Pitch（车头上抬or下压），横滚角Roll（车身向左或向右），航向角Yaw（车头朝哪个方向，一般就是小车转弯控制用的）*/
//对了 extern表明变量在别处，这里只进行声明

volatile float LED_CNT = 0.0; //LED计数器，已经亮了多长时间
/*（gpt说这个时间最好用int而不是float，因为：
1，float存成一个无限小数，造成的误差更大
2，MSPM0G3507没有硬件浮点运算单元，即没有专门计算浮点数的硬件（在LED闪烁这种只需要“数了多少次”的场景中，浮点运算没有带来实际好处）
3，这个 LED_CNT 其实不是真正的时间（LED_CNT 记录的是“主循环执行了多少次”，并不是真正的毫秒数）
*/
volatile bool flag_LED = 0; 
/* flag_LED = 0：目前不需要点亮提示灯
flag_LED = 1：需要执行一次LED提示*/

/* USER CODE END PV */

//接下来就是：单片机上电以后，首先做什么？之后一直做什么？
/* USER CODE BEGIN PFP */
void Key_Scan(void);
void LED_Sound(void);
/* USER CODE END PFP */
 

int main(void)
{
    SYSCFG_DL_init();//初始化全部硬件
  /* USER CODE BEGIN 2 */
    printf("Hello World\r\n");//测试用的打印文字

    /* GYRO初始化 */ //这个是陀螺仪初始化
    Serial_JY61P_Zero_Yaw();
// Serial   → 串口通信
// JY61P    → 陀螺仪型号
// Zero     → 归零
// Yaw      → 航向角
    NVIC_EnableIRQ(UART_JY61P_INST_INT_IRQN);
    //允许JY61P串口在收到数据时打断当前程序，并进入对应的中断服务函数
    delay_ms(500);//等待（延时）500ms

    /* 编码器及PWM初始化 */
    Encoder_Init();
    //具体做了什么，要打开 Encoder.c 查看 Encoder_Init() 的函数内容。

    /* 使能控制定时器 */
    NVIC_EnableIRQ(TIMER_0_INST_INT_IRQN);//允许控制定时器中断
    DL_Timer_startCounter(TIMER_0_INST);//启动定时器

  /* USER CODE END 2 */

//进入永久主循环
    while (1) {

    /* 按键扫描 */
    Key_Scan();

    if(flag_en)         //使能控制开启//只有按下使能按键、允许小车工作时，才执行下面的路线判断和LED提示。
    {
        Follow_Route(); //路径控制总函数函数 //路线判断
        /* LED闪烁 */
        LED_Sound();
    }
    }

}




/* USER CODE BEGIN 4 */

/*
    * 定时器0中断服务函数
*/
void TIMER_0_INST_IRQHandler(void)
{
    switch (DL_TimerA_getPendingInterrupt(TIMER_0_INST)) {
    case DL_TIMERA_IIDX_ZERO: //TimerA的计数器到达0
        //flag位判断
        if(flag == 0 || flag_en == 0 || mode == 0)      Set_Pwm(0,0);
        //三个条件任选：当前路线状态暂停；软件控制开关没有开启；还没有选择有效的任务模式。则小车停止（左电机PWM=0;右也是）
        else if(flag_en)                                Control();
    break;

    default: //防止出现其他中断原因时误执行控制代码
    break;
    }
}

/*与普通函数不同，这个函数不是我们手动调用，
而是定时器到达设定时间后，由硬件自动进入。*/

/*
    * 按键扫描函数
    * 按键按下时，切换mode
    * 按键按下时，切换flag_en确认使能
*/
void Key_Scan(void)
{
    /* 模式切换按键 */
    if(DL_GPIO_readPins(KEY_PORT, KEY_S2_PIN) == 0) 
    // 它读取：
// KEY_PORT：按键所在GPIO端口
// KEY_S2_PIN：模式按键所在引脚

    {
        delay_ms(10); //延时消抖（先等待10ms让电平稳定）
        if(DL_GPIO_readPins(KEY_PORT, KEY_S2_PIN) == 0) //再次确认；因为如果第二次不是0了，那可能刚才只是干扰或抖动
        {
            while(!DL_GPIO_readPins(KEY_PORT, KEY_S2_PIN));//等待按键松开
            mode = (mode + 1) % 5; //模式0->1->2->3->4->0
        }
    }

    /* 使能按键 */
    if(DL_GPIO_readPins(KEY_PORT, KEY_EN_PIN) == 0)//这次读取的引脚换成KEY_EN_PIN
    {
        delay_ms(10);
        if(DL_GPIO_readPins(KEY_PORT, KEY_EN_PIN) == 0)
        {
            while(!DL_GPIO_readPins(KEY_PORT, KEY_EN_PIN));
            flag_en = 1 - flag_en;
        }
    }
}





/*
    * 编码器的GPIO中断函数
*/
void GROUP1_IRQHandler(void) //第1组中断的处理函数(和定时器中断一样，它通常不是我们手动调用的，而是硬件发生相应事件时自动进入)
{
    /* 运行编码器 */
    Encodering(); //估计定义在Encoder.c
}




/*
    * LED闪烁函数
*/
void LED_Sound(void)
{
    if(flag_LED)
    {
        LED_High;
        LED_CNT  = LED_CNT + 0.1;
        if(LED_CNT >= 800) 
        {
            LED_Low;
            LED_CNT = 0;//计数器清零
            flag_LED = 0;
        }
    }
}
/* USER CODE END 4 */