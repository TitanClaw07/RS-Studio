# Safety Warning & Disclaimer / 安全警示与免责声明

---

## 中文声明

1. **高风险机电设备警示**  
   本软件（**RS-Studio**）用于通过 CAN 总线直接控制灵足时代（RobStride）等高扭矩准直驱机器人关节电机（单轴峰值力矩可达 14~36 N·m）。不正确的接线、错误的电机型号配置、过高的 `Kp/Kd` 增益、未限位的机械结构、CAN 通信丢包或软件缺陷，均可能导致机械臂高速意外运动、机械碰撞、设备损坏甚至严重的人身伤害。

2. **使用者安全义务**  
   在将本软件连接至真实电机硬件之前，使用者必须自行确保：
   - 现场具备可靠的**物理硬件急停开关**（可直接切断电机动力电源），不得仅依赖软件急停按钮；
   - 首次上电调试时，机械臂工作空间内无人员、易碎品及障碍物，且已做好防护；
   - 已逐一核对每颗电机的 **CAN ID**、**真实型号（RS00 / RS06）** 与机械零位；
   - 任何新参数、新动作序列或重力补偿测试均须在低速、低刚度、有人值守监护的条件下进行。

3. **无担保与责任免除**  
   本软件依据 **MIT 开源许可证** 按“现状（AS IS）”免费提供，作者及贡献者不对本软件的适用性、可靠性、实时性、无错误性或针对特定用途的适配性作任何明示或暗示的担保。  
   在适用法律允许的最大范围内，无论在何种情况下，作者及贡献者均不对因使用、误用或无法使用本软件（包括但不限于电机损坏、控制器烧毁、结构撞毁、数据丢失或人身伤害）而引发的任何直接、间接、偶然、特殊或后果性损害承担任何法律或赔偿责任。

4. **非官方声明**  
   本项目为社区独立开发的开源工具，与灵足时代（RobStride）、PEAK-System 或其他硬件厂商无官方隶属或商业背书关系；相关商标均归其各自所有者所有。使用本软件即表示您已完整阅读、理解并同意上述全部条款。

---

## English Disclaimer

1. **High-Torque Actuation Hazard**  
   **RS-Studio** directly sends real-time torque and impedance commands over CAN bus to high-torque robotic actuators (up to 14–36 N·m peak torque). Improper wiring, mismatched motor models (`RS00` vs `RS06`), excessive gains, uncalibrated mechanical zeros, bus dropouts, or software bugs may cause sudden unexpected motion, equipment damage, or serious personal injury.

2. **User Responsibility**  
   Before energizing any hardware controlled by this software, you must ensure that:
   - An independent **hardware Emergency Stop (E-STOP)** capable of cutting motor power is installed and immediately accessible (never rely solely on software E-STOP);
   - The robot workspace is clear of personnel and obstacles;
   - Every actuator's CAN ID, physical model, and zero position have been individually verified;
   - Initial bring-up, homing, trajectory playback, and gravity compensation are performed cautiously at low speed under continuous human supervision.

3. **No Warranty & Limitation of Liability**  
   THIS SOFTWARE IS PROVIDED **"AS IS"**, WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE, AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES, PROPERTY LOSS, PERSONAL INJURY, OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT, OR OTHERWISE, ARISING FROM, OUT OF, OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.

4. **Affiliation Notice**  
   RS-Studio is an independent open-source community project and is not officially affiliated with or endorsed by RobStride, PEAK-System, or any other hardware manufacturer. By using this software, you acknowledge and accept all terms above.
