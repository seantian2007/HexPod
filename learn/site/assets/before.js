/* "Before you start" box shown at the top of Build and every stage page (rendered by core.js into #before).
   One HTML string per page and language. Links are relative to a page one folder deep. */
const BEFORE_I18N = {
  en: {
    bfT: 'Before you start',
    bf_build: `<dl class="bfl">
<dt>Read first</dt><dd>Nothing. This page is optional until <a href="../stage5/index.html">Stage 5</a>: Stages 0–4 need at most one leg.</dd>
<dt>Install for this stage</dt><dd>Arduino IDE with ESP32 support and one library (<a href="../setup/index.html#esp32">Setup, Step 5</a>), for Step 6 below. Python (<a href="../setup/index.html#python">Setup, Step 3</a>) to send the first commands from your laptop.</dd>
<dt>Hardware</dt><dd>The parts in Step 1, a 3D printer (or a printing service), hex drivers, a multimeter, and a bench power supply you can set to 7.4 V with a current limit.</dd>
<dt>Files you’ll use</dt><dd>The printable parts and assembly guide in <a href="https://github.com/rookidroid/hexapod">rookidroid/hexapod</a>; our sketches <code>learn/firmware/i2c_scan</code> and <code>learn/firmware/messenger</code> (<a href="../setup/index.html#code">how to download</a>).</dd>
</dl>`,
    bf_s0: `<dl class="bfl">
<dt>Read first</dt><dd>Nothing: every unit and formula is introduced on this page.</dd>
<dt>Install for this stage</dt><dd>Nothing for the page and the online notebook. To try it on a real servo: the Arduino IDE set up for a Nano (<a href="../setup/index.html#nano">Setup, Step 5</a>).</dd>
<dt>Hardware</dt><dd>Optional: one of the robot’s servos, an Arduino Nano, a bench power supply, three jumper wires. No hardware? The notebook uses our measurements.</dd>
<dt>Files you’ll use</dt><dd><code>learn/notebooks/stage0_servo.py</code>; the sketch <code>learn/firmware/stage0_servo</code> (type a pulse width, the servo moves).</dd>
</dl>`,
    bf_s1: `<dl class="bfl">
<dt>Read first</dt><dd><a href="../stage0/index.html">Stage 0</a> helps (what a servo angle is). Sine and cosine are reviewed in Step 1.</dd>
<dt>Install for this stage</dt><dd>Nothing for the online notebook. To run it on your computer: Python and marimo (<a href="../setup/index.html#python">Setup, Steps 3–4</a>).</dd>
<dt>Hardware</dt><dd>Only for the bonus: one assembled leg on the robot’s board, running the messenger firmware (<a href="../build/index.html">Build</a>), with its port set in Python (<a href="../setup/index.html#port">Setup, Step 6</a>).</dd>
<dt>Files you’ll use</dt><dd><code>learn/notebooks/stage1_fk.py</code>; the finished version of the same code is <code>utils/fk.py</code>.</dd>
</dl>`,
    bf_s2: `<dl class="bfl">
<dt>Read first</dt><dd><a href="../stage0/index.html">Stage 0</a> (pulse width to angle) and <a href="../stage1/index.html">Stage 1</a> (joint angle conventions).</dd>
<dt>Install for this stage</dt><dd>Nothing new to work with our data. To calibrate your own robot: Python (<a href="../setup/index.html#python">Setup, Step 3</a>) and the serial port (<a href="../setup/index.html#port">Step 6</a>).</dd>
<dt>Hardware</dt><dd>Optional: the robot running the messenger firmware, a phone level app or a printed square, and a ruler.</dd>
<dt>Files you’ll use</dt><dd><code>learn/notebooks/stage2_cal.py</code>; your calibration table ends up in <code>constants.py</code>.</dd>
</dl>`,
    bf_s3: `<dl class="bfl">
<dt>Read first</dt><dd><a href="../stage1/index.html">Stage 1</a> (forward kinematics). Inverse trig and the law of cosines are reviewed here.</dd>
<dt>Install for this stage</dt><dd>Nothing new. For the robot bonus: Python and the serial port (<a href="../setup/index.html#python">Setup, Steps 3–6</a>).</dd>
<dt>Hardware</dt><dd>Only for the bonus: the whole robot, calibrated (<a href="../stage2/index.html">Stage 2</a>), because the bonus is a six-leg dance driven by your <code>ik()</code>.</dd>
<dt>Files you’ll use</dt><dd><code>learn/notebooks/stage3_ik.py</code>; finished code in <code>utils/ik.py</code>.</dd>
</dl>`,
    bf_s4: `<dl class="bfl">
<dt>Read first</dt><dd><a href="../stage1/index.html">Stage 1</a> and <a href="../stage3/index.html">Stage 3</a>. Derivatives and matrices are reviewed below.</dd>
<dt>Install for this stage</dt><dd>Nothing new. For the bonus: Python and the serial port (<a href="../setup/index.html#python">Setup, Steps 3–6</a>).</dd>
<dt>Hardware</dt><dd>Only for the bonus: the whole robot standing, and a USB power meter or clamp meter to read the battery current.</dd>
<dt>Files you’ll use</dt><dd><code>learn/notebooks/stage4_jacobian.py</code>; finished code in <code>utils/Jacobian.py</code>.</dd>
</dl>`,
    bf_s5: `<dl class="bfl">
<dt>Read first</dt><dd><a href="../stage3/index.html">Stage 3</a> (IK) and Stage 4’s column picture. Frames and rotations are reviewed below.</dd>
<dt>Install for this stage</dt><dd>Nothing new. For the bonus: Python and the serial port (<a href="../setup/index.html#python">Setup, Steps 3–6</a>).</dd>
<dt>Hardware</dt><dd>From here on the bonus needs the whole robot: all six legs assembled (<a href="../build/index.html">Build</a>) and calibrated (<a href="../stage2/index.html">Stage 2</a>). Test in the air on the bench supply first.</dd>
<dt>Files you’ll use</dt><dd><code>learn/notebooks/stage5_body.py</code>; finished code in <code>utils/body_ik.py</code> and <code>utils/Rotation.py</code>.</dd>
</dl>`,
    bf_s6: `<dl class="bfl">
<dt>Read first</dt><dd><a href="../stage5/index.html">Stage 5</a> (body_ik). Stage 4’s joint-speed idea helps.</dd>
<dt>Install for this stage</dt><dd>For driving the robot: Python with pygame, and a gamepad that pygame can see (<a href="../setup/index.html#gamepad">Setup, Step 7</a>). Nothing new for the page and the online notebook.</dd>
<dt>Hardware</dt><dd>The whole calibrated robot on its <b>battery</b>: standing and walking draw more than 5 A, more than a typical bench supply gives. A gamepad (or the keyboard). A clear floor, about 1 m × 1 m.</dd>
<dt>Files you’ll use</dt><dd><code>learn/notebooks/stage6_gait.py</code>; <code>telop.py</code> drives the robot, using <code>utils/walker.py</code>, <code>utils/gaits.py</code> and <code>utils/gamepad.py</code>.</dd>
</dl>`,
    bf_s7: `<dl class="bfl">
<dt>Read first</dt><dd><a href="../stage6/index.html">Stage 6</a>, and the messenger firmware from <a href="../build/index.html">Build</a>. No C++ needed to read this page.</dd>
<dt>Install for this stage</dt><dd>Nothing new for the page and notebook. To run the new firmware: the Arduino IDE with ESP32 support and the Adafruit PWM Servo Driver library (<a href="../setup/index.html#esp32">Setup, Step 5</a>).</dd>
<dt>Hardware</dt><dd>The whole robot, first hanging in the air, then on the floor. Keep the messenger sketch nearby: uploading it again takes you back to Stage 6 in a minute.</dd>
<dt>Files you’ll use</dt><dd><code>learn/notebooks/stage7_realtime.py</code>. The firmware is on the <code>dev-code_wifi</code> branch (<a href="../setup/index.html#code">Setup, Step 2</a>): open <code>firmware/hexapod/hexapod.ino</code> in the Arduino IDE (it compiles the files in <code>src/core/</code> automatically) and upload. Drive it with <code>python3 esp_teleop.py --serial</code> from the same branch.</dd>
</dl>`,
    bf_s8: `<dl class="bfl">
<dt>Read first</dt><dd><a href="../stage4/index.html">Stage 4</a>, <a href="../stage5/index.html">Stage 5</a> and <a href="../stage7/index.html">Stage 7</a>. Vectors, atan2 and averages are reviewed below.</dd>
<dt>Install for this stage</dt><dd>Nothing new for the page and notebook. On the robot: the same Arduino setup as Stage 7 (<a href="../setup/index.html#esp32">Setup, Step 5</a>); the sensor test sketch needs no extra libraries.</dd>
<dt>Hardware</dt><dd>Only for the real robot: an IMU board (we used an Adafruit LSM6DSOX, I²C address 0x6A) and a current sensor board (Adafruit INA260, moved from 0x40 to 0x44 by bridging its A1 pad with solder; Step 1 below explains why). It replaces the J8–J9 jumper, so all servo current flows through it (Step 6). Both connect to the same two I²C wires as the servo chips. You need a soldering iron, header pins and a few jumper wires. Soldering for the first time? Practise on a spare header first.</dd>
<dt>Files you’ll use</dt><dd><code>learn/notebooks/stage8_sensing.py</code>. On <code>dev-code_wifi</code>: <code>firmware/sensor_test/sensor_test.ino</code> prints raw sensor readings; check that <code>learn/firmware/i2c_scan</code> finds 0x40, 0x41, 0x44 and 0x6A. The Wi-Fi version of <code>firmware/hexapod</code> prints its network name (<code>hexapod-XXXX</code>) and password in the Serial Monitor after upload; join that network and the robot is at <code>192.168.4.1</code>.</dd>
</dl>`,
    bf_s9: `<dl class="bfl">
<dt>Read first</dt><dd><a href="../stage4/index.html">Stage 4</a> (matrices), <a href="../stage6/index.html">Stage 6</a> (odometry) and <a href="../stage8/index.html">Stage 8</a> (sensors and noise). Averages, the bell curve and matrix products are reviewed below.</dd>
<dt>Install for this stage</dt><dd>Nothing new. Python is optional (<a href="../setup/index.html#notebook">Setup, Step 4</a>).</dd>
<dt>Hardware</dt><dd>None. Everything runs in simulation, with numbers from our robot.</dd>
<dt>Files you’ll use</dt><dd><code>learn/notebooks/stage9_estimation.py</code>.</dd>
</dl>`,
  },
  zh: {
    bfT: '开始之前',
    bf_build: `<dl class="bfl">
<dt>先读</dt><dd>不需要。到<a href="../stage5/index.html">阶段 5</a> 之前这一页都是可选的：阶段 0–4 最多只要一条腿。</dd>
<dt>本阶段要装</dt><dd>带 ESP32 支持和一个库的 Arduino IDE（<a href="../setup/index.html#esp32">配置页第 5 步</a>），下面第 6 步要用。Python（<a href="../setup/index.html#python">配置页第 3 步</a>），用来从电脑发出第一批指令。</dd>
<dt>硬件</dt><dd>第 1 步列出的零件、3D 打印机（或打印服务）、内六角螺丝刀、万用表，以及能设 7.4 V 并限流的可调电源。</dd>
<dt>用到的文件</dt><dd><a href="https://github.com/rookidroid/hexapod">rookidroid/hexapod</a> 里的打印件和组装指南；我们的 sketch <code>learn/firmware/i2c_scan</code> 和 <code>learn/firmware/messenger</code>（<a href="../setup/index.html#code">怎么下载</a>）。</dd>
</dl>`,
    bf_s0: `<dl class="bfl">
<dt>先读</dt><dd>不需要：每个单位和公式都在本页介绍。</dd>
<dt>本阶段要装</dt><dd>页面和在线 notebook 什么都不用装。想在真舵机上试：配置好 Nano 的 Arduino IDE（<a href="../setup/index.html#nano">配置页第 5 步</a>）。</dd>
<dt>硬件</dt><dd>可选：机器人用的舵机一个、Arduino Nano、可调电源、三根杜邦线。没有硬件？notebook 用的是我们测的数据。</dd>
<dt>用到的文件</dt><dd><code>learn/notebooks/stage0_servo.py</code>；sketch <code>learn/firmware/stage0_servo</code>（输入脉宽，舵机就转过去）。</dd>
</dl>`,
    bf_s1: `<dl class="bfl">
<dt>先读</dt><dd><a href="../stage0/index.html">阶段 0</a> 有帮助（舵机角度是什么）。sin 和 cos 在第 1 步复习。</dd>
<dt>本阶段要装</dt><dd>在线 notebook 不用装。想在自己电脑上跑：Python 和 marimo（<a href="../setup/index.html#python">配置页第 3–4 步</a>）。</dd>
<dt>硬件</dt><dd>只有加分项需要：一条装在控制板上的腿，运行传话固件（<a href="../build/index.html">组装</a>），并在 Python 里设好端口（<a href="../setup/index.html#port">配置页第 6 步</a>）。</dd>
<dt>用到的文件</dt><dd><code>learn/notebooks/stage1_fk.py</code>；同样代码的完成版是 <code>utils/fk.py</code>。</dd>
</dl>`,
    bf_s2: `<dl class="bfl">
<dt>先读</dt><dd><a href="../stage0/index.html">阶段 0</a>（脉宽到角度）和<a href="../stage1/index.html">阶段 1</a>（关节角约定）。</dd>
<dt>本阶段要装</dt><dd>用我们的数据不需要装新东西。标定自己的机器人：Python（<a href="../setup/index.html#python">配置页第 3 步</a>）和串口（<a href="../setup/index.html#port">第 6 步</a>）。</dd>
<dt>硬件</dt><dd>可选：运行传话固件的机器人、手机水平仪 app 或打印的直角尺、一把尺子。</dd>
<dt>用到的文件</dt><dd><code>learn/notebooks/stage2_cal.py</code>；标定表最后写进 <code>constants.py</code>。</dd>
</dl>`,
    bf_s3: `<dl class="bfl">
<dt>先读</dt><dd><a href="../stage1/index.html">阶段 1</a>（正运动学）。反三角函数和余弦定理在本页复习。</dd>
<dt>本阶段要装</dt><dd>没有新东西。实机加分项：Python 和串口（<a href="../setup/index.html#python">配置页第 3–6 步</a>）。</dd>
<dt>硬件</dt><dd>只有加分项需要：标定好的整机（<a href="../stage2/index.html">阶段 2</a>），因为加分项是用你的 <code>ik()</code> 驱动的六腿舞蹈。</dd>
<dt>用到的文件</dt><dd><code>learn/notebooks/stage3_ik.py</code>；完成版在 <code>utils/ik.py</code>。</dd>
</dl>`,
    bf_s4: `<dl class="bfl">
<dt>先读</dt><dd><a href="../stage1/index.html">阶段 1</a> 和<a href="../stage3/index.html">阶段 3</a>。导数和矩阵在下面复习。</dd>
<dt>本阶段要装</dt><dd>没有新东西。加分项：Python 和串口（<a href="../setup/index.html#python">配置页第 3–6 步</a>）。</dd>
<dt>硬件</dt><dd>只有加分项需要：站起来的整机，以及读电池电流用的 USB 电流表或钳形表。</dd>
<dt>用到的文件</dt><dd><code>learn/notebooks/stage4_jacobian.py</code>；完成版在 <code>utils/Jacobian.py</code>。</dd>
</dl>`,
    bf_s5: `<dl class="bfl">
<dt>先读</dt><dd><a href="../stage3/index.html">阶段 3</a>（IK）和阶段 4 的“按列看”。坐标系和旋转在下面复习。</dd>
<dt>本阶段要装</dt><dd>没有新东西。加分项：Python 和串口（<a href="../setup/index.html#python">配置页第 3–6 步</a>）。</dd>
<dt>硬件</dt><dd>从这里开始加分项需要整机：六条腿装好（<a href="../build/index.html">组装</a>）并标定（<a href="../stage2/index.html">阶段 2</a>）。先架空、用可调电源测试。</dd>
<dt>用到的文件</dt><dd><code>learn/notebooks/stage5_body.py</code>；完成版在 <code>utils/body_ik.py</code> 和 <code>utils/Rotation.py</code>。</dd>
</dl>`,
    bf_s6: `<dl class="bfl">
<dt>先读</dt><dd><a href="../stage5/index.html">阶段 5</a>（body_ik）。阶段 4 的关节速度思路有帮助。</dd>
<dt>本阶段要装</dt><dd>遥控机器人：带 pygame 的 Python，以及 pygame 能识别的手柄（<a href="../setup/index.html#gamepad">配置页第 7 步</a>）。页面和在线 notebook 不用装新东西。</dd>
<dt>硬件</dt><dd>标定好的整机，用<b>电池</b>供电：站立和行走电流超过 5 A，比一般可调电源能给的多。手柄（或键盘）。一块约 1 m × 1 m 的空地。</dd>
<dt>用到的文件</dt><dd><code>learn/notebooks/stage6_gait.py</code>；<code>telop.py</code> 负责遥控，用到 <code>utils/walker.py</code>、<code>utils/gaits.py</code> 和 <code>utils/gamepad.py</code>。</dd>
</dl>`,
    bf_s7: `<dl class="bfl">
<dt>先读</dt><dd><a href="../stage6/index.html">阶段 6</a>，以及<a href="../build/index.html">组装</a>页的传话固件。读本页不需要会 C++。</dd>
<dt>本阶段要装</dt><dd>页面和 notebook 不用装新东西。要运行新固件：带 ESP32 支持和 Adafruit PWM Servo Driver 库的 Arduino IDE（<a href="../setup/index.html#esp32">配置页第 5 步</a>）。</dd>
<dt>硬件</dt><dd>整机，先架空，再落地。传话 sketch 留着：重新上传它，一分钟就能回到阶段 6 的状态。</dd>
<dt>用到的文件</dt><dd><code>learn/notebooks/stage7_realtime.py</code>。固件在 <code>dev-code_wifi</code> 分支（<a href="../setup/index.html#code">配置页第 2 步</a>）：在 Arduino IDE 里打开 <code>firmware/hexapod/hexapod.ino</code>（它会自动编译 <code>src/core/</code> 里的文件）并上传。用同一分支的 <code>python3 esp_teleop.py --serial</code> 遥控。</dd>
</dl>`,
    bf_s8: `<dl class="bfl">
<dt>先读</dt><dd><a href="../stage4/index.html">阶段 4</a>、<a href="../stage5/index.html">阶段 5</a> 和<a href="../stage7/index.html">阶段 7</a>。向量、atan2 和平均值在下面复习。</dd>
<dt>本阶段要装</dt><dd>页面和 notebook 不用装新东西。实机上：和阶段 7 一样的 Arduino 配置（<a href="../setup/index.html#esp32">配置页第 5 步</a>）；传感器测试 sketch 不需要额外的库。</dd>
<dt>硬件</dt><dd>只有实机部分需要：一块 IMU 板（我们用 Adafruit LSM6DSOX，I²C 地址 0x6A）和一块电流传感器板（Adafruit INA260，用焊锡把 A1 焊盘连起来，地址从 0x40 改到 0x44，原因见下面第 1 步）。它替换掉 J8–J9 跳线，所有舵机电流都从它流过（第 6 步）。两块都接在舵机芯片用的那两根 I²C 线上。需要电烙铁、排针和几根杜邦线。第一次焊接？先在多余的排针上练练。</dd>
<dt>用到的文件</dt><dd><code>learn/notebooks/stage8_sensing.py</code>。<code>dev-code_wifi</code> 分支上：<code>firmware/sensor_test/sensor_test.ino</code> 打印传感器原始读数；用 <code>learn/firmware/i2c_scan</code> 确认能找到 0x40、0x41、0x44 和 0x6A。Wi-Fi 版的 <code>firmware/hexapod</code> 上传后会在 Serial Monitor 里打印网络名（<code>hexapod-XXXX</code>）和密码；连上这个网络，机器人地址是 <code>192.168.4.1</code>。</dd>
</dl>`,
    bf_s9: `<dl class="bfl">
<dt>先读</dt><dd><a href="../stage4/index.html">阶段 4</a>（矩阵）、<a href="../stage6/index.html">阶段 6</a>（里程计）和<a href="../stage8/index.html">阶段 8</a>（传感器与噪声）。平均值、钟形曲线和矩阵乘法在下面复习。</dd>
<dt>本阶段要装</dt><dd>没有新东西。Python 可选（<a href="../setup/index.html#notebook">配置页第 4 步</a>）。</dd>
<dt>硬件</dt><dd>不需要。全部在仿真里运行，用的是我们机器人的数据。</dd>
<dt>用到的文件</dt><dd><code>learn/notebooks/stage9_estimation.py</code>。</dd>
</dl>`,
  },
};
BEFORE_I18N.es = {
  bfT: 'Antes de empezar',
  bf_build: `<dl class="bfl">
<dt>Lee primero</dt><dd>Nada. Esta página es opcional hasta la <a href="../stage5/index.html">Etapa 5</a>: las Etapas 0–4 necesitan como mucho una pata.</dd>
<dt>Instala para esta etapa</dt><dd>El Arduino IDE con soporte para ESP32 y una biblioteca (<a href="../setup/index.html#esp32">Preparación, paso 5</a>), para el paso 6 de abajo. Python (<a href="../setup/index.html#python">Preparación, paso 3</a>) para enviar los primeros comandos desde tu ordenador.</dd>
<dt>Hardware</dt><dd>Las piezas del paso 1, una impresora 3D (o un servicio de impresión), llaves Allen, un multímetro y una fuente de alimentación de laboratorio que puedas fijar en 7.4 V con límite de corriente.</dd>
<dt>Archivos que usarás</dt><dd>Las piezas imprimibles y la guía de montaje de <a href="https://github.com/rookidroid/hexapod">rookidroid/hexapod</a>; nuestros sketches <code>learn/firmware/i2c_scan</code> y <code>learn/firmware/messenger</code> (<a href="../setup/index.html#code">cómo descargarlos</a>).</dd>
</dl>`,
  bf_s0: `<dl class="bfl">
<dt>Lee primero</dt><dd>Nada: cada unidad y fórmula se presenta en esta página.</dd>
<dt>Instala para esta etapa</dt><dd>Nada para la página y el cuaderno en línea. Para probarlo con un servo real: el Arduino IDE preparado para un Nano (<a href="../setup/index.html#nano">Preparación, paso 5</a>).</dd>
<dt>Hardware</dt><dd>Opcional: uno de los servos del robot, un Arduino Nano, una fuente de laboratorio y tres cables. ¿Sin hardware? El cuaderno usa nuestras mediciones.</dd>
<dt>Archivos que usarás</dt><dd><code>learn/notebooks/stage0_servo.py</code>; el sketch <code>learn/firmware/stage0_servo</code> (escribes un ancho de pulso y el servo se mueve).</dd>
</dl>`,
  bf_s1: `<dl class="bfl">
<dt>Lee primero</dt><dd>La <a href="../stage0/index.html">Etapa 0</a> ayuda (qué es el ángulo de un servo). Seno y coseno se repasan en el paso 1.</dd>
<dt>Instala para esta etapa</dt><dd>Nada para el cuaderno en línea. Para ejecutarlo en tu ordenador: Python y marimo (<a href="../setup/index.html#python">Preparación, pasos 3–4</a>).</dd>
<dt>Hardware</dt><dd>Solo para el extra: una pata montada en la placa del robot, con el firmware mensajero (<a href="../build/index.html">Construcción</a>) y su puerto configurado en Python (<a href="../setup/index.html#port">Preparación, paso 6</a>).</dd>
<dt>Archivos que usarás</dt><dd><code>learn/notebooks/stage1_fk.py</code>; la versión terminada del mismo código es <code>utils/fk.py</code>.</dd>
</dl>`,
  bf_s2: `<dl class="bfl">
<dt>Lee primero</dt><dd><a href="../stage0/index.html">Etapa 0</a> (de ancho de pulso a ángulo) y <a href="../stage1/index.html">Etapa 1</a> (convenciones de ángulos).</dd>
<dt>Instala para esta etapa</dt><dd>Nada nuevo para trabajar con nuestros datos. Para calibrar tu propio robot: Python (<a href="../setup/index.html#python">Preparación, paso 3</a>) y el puerto serie (<a href="../setup/index.html#port">paso 6</a>).</dd>
<dt>Hardware</dt><dd>Opcional: el robot con el firmware mensajero, una app de nivel en el móvil o una escuadra impresa, y una regla.</dd>
<dt>Archivos que usarás</dt><dd><code>learn/notebooks/stage2_cal.py</code>; tu tabla de calibración acaba en <code>constants.py</code>.</dd>
</dl>`,
  bf_s3: `<dl class="bfl">
<dt>Lee primero</dt><dd><a href="../stage1/index.html">Etapa 1</a> (cinemática directa). La trigonometría inversa y el teorema del coseno se repasan aquí.</dd>
<dt>Instala para esta etapa</dt><dd>Nada nuevo. Para el extra con el robot: Python y el puerto serie (<a href="../setup/index.html#python">Preparación, pasos 3–6</a>).</dd>
<dt>Hardware</dt><dd>Solo para el extra: el robot completo y calibrado (<a href="../stage2/index.html">Etapa 2</a>), porque el extra es un baile de seis patas movido por tu <code>ik()</code>.</dd>
<dt>Archivos que usarás</dt><dd><code>learn/notebooks/stage3_ik.py</code>; código terminado en <code>utils/ik.py</code>.</dd>
</dl>`,
  bf_s4: `<dl class="bfl">
<dt>Lee primero</dt><dd><a href="../stage1/index.html">Etapa 1</a> y <a href="../stage3/index.html">Etapa 3</a>. Derivadas y matrices se repasan más abajo.</dd>
<dt>Instala para esta etapa</dt><dd>Nada nuevo. Para el extra: Python y el puerto serie (<a href="../setup/index.html#python">Preparación, pasos 3–6</a>).</dd>
<dt>Hardware</dt><dd>Solo para el extra: el robot completo de pie y un medidor USB o una pinza amperimétrica para leer la corriente de la batería.</dd>
<dt>Archivos que usarás</dt><dd><code>learn/notebooks/stage4_jacobian.py</code>; código terminado en <code>utils/Jacobian.py</code>.</dd>
</dl>`,
  bf_s5: `<dl class="bfl">
<dt>Lee primero</dt><dd><a href="../stage3/index.html">Etapa 3</a> (IK) y la lectura por columnas de la Etapa 4. Sistemas de referencia y rotaciones se repasan más abajo.</dd>
<dt>Instala para esta etapa</dt><dd>Nada nuevo. Para el extra: Python y el puerto serie (<a href="../setup/index.html#python">Preparación, pasos 3–6</a>).</dd>
<dt>Hardware</dt><dd>Desde aquí el extra necesita el robot completo: las seis patas montadas (<a href="../build/index.html">Construcción</a>) y calibradas (<a href="../stage2/index.html">Etapa 2</a>). Prueba primero en el aire con la fuente de laboratorio.</dd>
<dt>Archivos que usarás</dt><dd><code>learn/notebooks/stage5_body.py</code>; código terminado en <code>utils/body_ik.py</code> y <code>utils/Rotation.py</code>.</dd>
</dl>`,
  bf_s6: `<dl class="bfl">
<dt>Lee primero</dt><dd><a href="../stage5/index.html">Etapa 5</a> (body_ik). La idea de velocidad articular de la Etapa 4 ayuda.</dd>
<dt>Instala para esta etapa</dt><dd>Para conducir el robot: Python con pygame y un mando que pygame reconozca (<a href="../setup/index.html#gamepad">Preparación, paso 7</a>). Nada nuevo para la página y el cuaderno en línea.</dd>
<dt>Hardware</dt><dd>El robot completo y calibrado, con su <b>batería</b>: de pie y caminando consume más de 5 A, más de lo que da una fuente de laboratorio típica. Un mando (o el teclado). Un suelo despejado de aproximadamente 1 m × 1 m.</dd>
<dt>Archivos que usarás</dt><dd><code>learn/notebooks/stage6_gait.py</code>; <code>telop.py</code> conduce el robot, usando <code>utils/walker.py</code>, <code>utils/gaits.py</code> y <code>utils/gamepad.py</code>.</dd>
</dl>`,
  bf_s7: `<dl class="bfl">
<dt>Lee primero</dt><dd><a href="../stage6/index.html">Etapa 6</a> y el firmware mensajero de <a href="../build/index.html">Construcción</a>. No hace falta saber C++ para leer esta página.</dd>
<dt>Instala para esta etapa</dt><dd>Nada nuevo para la página y el cuaderno. Para ejecutar el nuevo firmware: el Arduino IDE con soporte para ESP32 y la biblioteca Adafruit PWM Servo Driver (<a href="../setup/index.html#esp32">Preparación, paso 5</a>).</dd>
<dt>Hardware</dt><dd>El robot completo, primero colgado en el aire y luego en el suelo. Ten a mano el sketch mensajero: volver a subirlo te devuelve a la Etapa 6 en un minuto.</dd>
<dt>Archivos que usarás</dt><dd><code>learn/notebooks/stage7_realtime.py</code>. El firmware está en la rama <code>dev-code_wifi</code> (<a href="../setup/index.html#code">Preparación, paso 2</a>): abre <code>firmware/hexapod/hexapod.ino</code> en el Arduino IDE (compila automáticamente los archivos de <code>src/core/</code>) y súbelo. Condúcelo con <code>python3 esp_teleop.py --serial</code> de la misma rama.</dd>
</dl>`,
  bf_s8: `<dl class="bfl">
<dt>Lee primero</dt><dd><a href="../stage4/index.html">Etapa 4</a>, <a href="../stage5/index.html">Etapa 5</a> y <a href="../stage7/index.html">Etapa 7</a>. Vectores, atan2 y promedios se repasan más abajo.</dd>
<dt>Instala para esta etapa</dt><dd>Nada nuevo para la página y el cuaderno. En el robot: la misma preparación de Arduino que en la Etapa 7 (<a href="../setup/index.html#esp32">Preparación, paso 5</a>); el sketch de prueba de sensores no necesita bibliotecas extra.</dd>
<dt>Hardware</dt><dd>Solo para el robot real: una placa IMU (usamos una Adafruit LSM6DSOX, dirección I²C 0x6A) y una placa de sensor de corriente (Adafruit INA260, cambiada de 0x40 a 0x44 uniendo su pad A1 con estaño; el paso 1 explica por qué). Sustituye al puente J8–J9, así que toda la corriente de los servos pasa por ella (paso 6). Ambas se conectan a los mismos dos cables I²C que los chips de los servos. Necesitas un soldador, tiras de pines y algunos cables. ¿Primera vez soldando? Practica antes con una tira de pines de sobra.</dd>
<dt>Archivos que usarás</dt><dd><code>learn/notebooks/stage8_sensing.py</code>. En <code>dev-code_wifi</code>: <code>firmware/sensor_test/sensor_test.ino</code> imprime las lecturas en bruto de los sensores; comprueba que <code>learn/firmware/i2c_scan</code> encuentre 0x40, 0x41, 0x44 y 0x6A. La versión Wi-Fi de <code>firmware/hexapod</code> imprime en el Serial Monitor, tras subirla, el nombre de su red (<code>hexapod-XXXX</code>) y la contraseña; conéctate a esa red y el robot estará en <code>192.168.4.1</code>.</dd>
</dl>`,
  bf_s9: `<dl class="bfl">
<dt>Lee primero</dt><dd><a href="../stage4/index.html">Etapa 4</a> (matrices), <a href="../stage6/index.html">Etapa 6</a> (odometría) y <a href="../stage8/index.html">Etapa 8</a> (sensores y ruido). Promedios, la campana de Gauss y el producto de matrices se repasan más abajo.</dd>
<dt>Instala para esta etapa</dt><dd>Nada nuevo. Python es opcional (<a href="../setup/index.html#notebook">Preparación, paso 4</a>).</dd>
<dt>Hardware</dt><dd>Ninguno. Todo se ejecuta en simulación, con números de nuestro robot.</dd>
<dt>Archivos que usarás</dt><dd><code>learn/notebooks/stage9_estimation.py</code>.</dd>
</dl>`,
};
