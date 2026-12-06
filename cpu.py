import sys
import json
import struct

# --- 常量定义 ---
AOK, HLT, ADR, INS = 1, 2, 3, 4

RAX, RCX, RDX, RBX, RSP, RBP, RSI, RDI = 0, 1, 2, 3, 4, 5, 6, 7
R8, R9, R10, R11, R12, R13, R14, RNONE = 8, 9, 10, 11, 12, 13, 14, 15

I_HALT, I_NOP, I_RRMOVQ, I_IRMOVQ = 0, 1, 2, 3
I_RMMOVQ, I_MRMOVQ, I_ALU, I_JMP = 4, 5, 6, 7
I_CALL, I_RET, I_PUSHQ, I_POPQ = 8, 9, 10, 11

class Y86Simulator:
    def __init__(self, mem_size=8192):
        self.REG_NAMES = {
            0: "rax", 1: "rcx", 2: "rdx", 3: "rbx", 4: "rsp", 5: "rbp", 6: "rsi", 7: "rdi",
            8: "r8", 9: "r9", 10: "r10", 11: "r11", 12: "r12", 13: "r13", 14: "r14"
        }
        self.mem_size = mem_size
        self.memory = bytearray(mem_size)
        self.PC = 0
        self.STAT = AOK
        
        self.REG = {i: 0 for i in range(15)}
        self.REG[RNONE] = 0 
        
        self.CC = {"ZF": 1, "SF": 0, "OF": 0}
        
        # CPU 内部暂存器 / 数据通路状态变量 (用于在多周期状态机的各阶段间传递当前指令的数据)
        self.icode = I_NOP
        self.ifun = 0
        self.rA = RNONE
        self.rB = RNONE
        self.valC = 0
        self.valP = 0
        self.valA = 0
        self.valB = 0
        self.valE = 0
        self.valM = 0
        self.Cnd = False

        self.trace = []

    # ---------------- 辅助方法 ----------------
    def to_signed64(self, val):
        """将无符号 64 位整数截断并转换为有符号补码整数"""
        val = val & 0xFFFFFFFFFFFFFFFF
        if val & 0x8000000000000000:
            val -= 0x10000000000000000
        return val
    
    def sign_extend(self, val, bits=64):
        """将指定位数的无符号整数转换为补码有符号整数"""
        sign_bit = 1 << (bits - 1)
        return (val & (sign_bit - 1)) - (val & sign_bit)
    
    def uint64(self, val):
        """将数值截断为 64 位无符号整数"""
        return val & 0xFFFFFFFFFFFFFFFF
        
    def read_mem(self, addr, size):
        """从指定内存地址读取指定字节数的数据，若地址越界则触发 ADR 异常"""
        if addr < 0 or addr + size > self.mem_size:
            self.STAT = ADR
            return 0
        data = self.memory[addr : addr+size]
        if size == 1:
            return data[0]
        elif size == 8:
            return struct.unpack('<Q', data)[0]
        return 0

    def write_mem(self, addr, size, val):
        """将数据写入指定的内存地址，若地址越界则触发 ADR 异常"""
        if addr < 0 or addr + size > self.mem_size:
            self.STAT = ADR
            return
        if size == 8:
            self.memory[addr : addr+size] = struct.pack('<Q', self.uint64(val))
            
    def check_cond(self, ifun):
        """根据当前条件码寄存器，判断跳转或条件传送是否满足"""
        zf, sf, of = self.CC["ZF"], self.CC["SF"], self.CC["OF"]
        if ifun == 0: return True                  
        if ifun == 1: return (sf ^ of) | zf        
        if ifun == 2: return sf ^ of               
        if ifun == 3: return zf                    
        if ifun == 4: return not zf                
        if ifun == 5: return not (sf ^ of)         
        if ifun == 6: return not (sf ^ of) and not zf 
        return False

    # ---------------- 核心 FSM 逻辑 (需实现) ----------------
    
    def fetch(self):
        """
        取指阶段 (Fetch)
        任务:
        1. 从 self.PC 指向的内存地址读取指令字节 (icode 和 ifun)。
           如果内存地址非法，将 self.STAT 置为 ADR 并 return。
        2. 验证 icode 的合法性。如果不属于标准指令集，将 self.STAT 置为 INS 并 return。
           如果遇到 halt 指令，将 self.STAT 置为 HLT 并 return。
        3. 根据 icode 判断该指令是否需要寄存器指示符字节 (need_reg) 和 8 字节常数 (need_valC)。
        4. 如果 need_reg，读取寄存器指示符并分别赋值给 self.rA 和 self.rB。
        5. 如果 need_valC，读取 8 字节常数赋值给 self.valC。
        6. 计算出下一条指令的地址，并赋值给 self.valP。
        
        提示: 使用 read_mem(addr, size) 读取内存。注意更新地址偏移量。
        """
        #取指超过了最大内存，内存地址非法（任务1）
        if self.PC < 0 or self.PC >= self.mem_size:
            self.STAT = ADR
            return

        byte0 = self.read_mem(self.PC, 1)
        if self.STAT != AOK: return
        
        # 已经为你提取出了当前指令的操作码，请保留下方两条赋值，继续向下实现
        self.icode = byte0 >> 4
        self.ifun = byte0 & 0x0F
        
        # TODO: 请在此处实现取指阶段的完整逻辑
        #非法指令：合法icode只有0x0~0xB（任务2）
        if self.icode > I_POPQ: #icode超过0xB
            self.STAT = INS
            return

        #halt：停机，不再算valP（任务2）
        if self.icode == I_HALT:
            self.STAT = HLT
            return

        #这条指令带不带寄存器字节/8字节常数（任务3）
        #  有寄存器字节：rrmovq/cmov(2)、irmovq(3)、rmmovq(4)、mrmovq(5)、OPq(6)、pushq(10)、popq(11)
        #  没有寄存器字节：halt(0)、nop(1)、jXX(7)、call(8)、ret(9)
        need_reg  = self.icode in (I_RRMOVQ, I_IRMOVQ, I_RMMOVQ, I_MRMOVQ,
                                   I_ALU, I_PUSHQ, I_POPQ)
        need_valC = self.icode in (I_IRMOVQ, I_RMMOVQ, I_MRMOVQ, I_JMP, I_CALL)

        #先复位
        self.rA = RNONE
        self.rB = RNONE
        self.valC = 0

        offset = 1 #已经吃掉了icode/ifun这1个字节

        #如果需要寄存器字节，则读取寄存器字节（任务4）
        if need_reg:
            byte1 = self.read_mem(self.PC + offset, 1) #读寄存器字节
            #检查read_mem是否成功
            if self.STAT != AOK:
                return
            self.rA = byte1 >> 4 #高4位
            self.rB = byte1 & 0x0F #低4位
            offset += 1 #累计已完成操作的字节数

        #如果需要8字节常数，则读取8字节常数（任务5）
        if need_valC:
            self.valC = self.read_mem(self.PC + offset, 8) #读取8字节常数
            #检查read_mem是否成功
            if self.STAT != AOK:
                return
            offset += 8 #累计已完成操作的字节数

        #求valP（任务6）
        self.valP = self.PC + offset
        
        #pass

    def decode(self):
        """
        译码阶段 (Decode)
        任务:
        1. 根据 self.icode 判断需要读取哪些寄存器，设置 srcA 和 srcB。
           注意：某些指令（如 pushq, popq, call, ret）隐式使用 %rsp 作为源操作数，需特殊处理。
        2. 从寄存器文件 (self.REG) 中读取 srcA 和 srcB 的值，分别赋值给 self.valA 和 self.valB。
           如果 src 不存在 (RNONE)，则读取值为 0。
        """
        srcA = RNONE
        srcB = RNONE
        
        # TODO: 请在此处实现译码阶段的完整逻辑，正确设置 srcA 和 srcB，并读取赋值给 valA 和 valB
        #按icode决定要读哪两个寄存器（任务1）
        if self.icode == I_RRMOVQ: #rrmovq/cmovXX
            srcA = self.rA
        elif self.icode == I_RMMOVQ or self.icode == I_ALU: #rmmovq/OPq
            srcA = self.rA
            srcB = self.rB
        elif self.icode == I_MRMOVQ: #mrmovq
            srcB = self.rB
        elif self.icode == I_CALL: #call，隐式%rsp
            srcB = RSP
        elif self.icode == I_RET or self.icode == I_POPQ: #ret/popq
            srcA = RSP
            srcB = RSP
        elif self.icode == I_PUSHQ: #pushq
            srcA = self.rA
            srcB = RSP
        #其余（irmovq/jXX/halt/nop）都不需要，保持RNONE

        #从寄存器文件读出valA/valB（任务2）
        self.valA = self.REG[srcA] if srcA != RNONE else 0 #RNONE表示"无源寄存器"，读0
        self.valB = self.REG[srcB] if srcB != RNONE else 0

        #pass

    def execute(self):
        """
        执行阶段 (Execute)
        任务:
        1. 初始化 self.valE = 0 和 self.Cnd = False。
        2. 为 ALU 运算准备操作数 aluA 和 aluB。它们的值取决于当前的指令 (self.icode)。
           例如：算术运算时，aluA 取 valA，aluB 取 valB；
                 内存访问指令 (rmmovq, mrmovq) 需计算地址，aluA 取 valC，aluB 取 valB。
                 栈操作时，需进行 +8 或 -8 运算。
        3. 执行 ALU 逻辑：
           - 如果是普通地址计算，直接 valE = aluB + aluA (需截断至64位无符号整数，可调用 uint64)。
           - 如果是 OPq 指令 (I_ALU)，根据 self.ifun 执行相应的加减或位运算，
             并将结果赋值给 self.valE。
             * 重要：如果是 OPq 指令，还需根据运算结果正确更新条件码寄存器 self.CC ("ZF", "SF", "OF")。
               请使用 self.sign_extend() 将无符号数转为有符号数进行带符号运算和溢出判定。
        4. 条件判断 (针对 jXX 和 cmovXX)：调用 self.check_cond(self.ifun) 获取条件是否成立，赋值给 self.Cnd。
        """
        self.valE = 0
        self.Cnd = False
        
        aluA = 0
        aluB = 0
        #初始化本周期输出（任务1）
        
        # TODO: 请在此处实现执行阶段的完整逻辑，包含 ALU 运算、条件码更新和分支跳转判定
        #准备ALU的两个操作数（任务2）
        if self.icode == I_RRMOVQ: #rrmovq/cmovXX：把valA传给ALU
            aluA = self.valA
        elif self.icode == I_IRMOVQ: #irmovq：valE就是常数valC
            aluA = self.valC
        elif self.icode == I_RMMOVQ or self.icode == I_MRMOVQ: #访存：地址 = valC(+偏移) + valB(基址)
            aluA = self.sign_extend(self.valC, 64) #valC是8字节常数，可能为负偏移
            aluB = self.valB
        elif self.icode == I_ALU: #OPq：两个寄存器值
            aluA = self.valA
            aluB = self.valB
        elif self.icode == I_CALL or self.icode == I_PUSHQ: #入栈类：栈指针-8
            aluA = -8
            aluB = self.valB #decode已把%rsp读进valB
        elif self.icode == I_RET or self.icode == I_POPQ: #出栈类：栈指针+8
            aluA = 8
            aluB = self.valB

        #执行ALU逻辑（任务3）
        if self.icode == I_ALU:
        #如果是算术逻辑指令（Opq）
            a = self.sign_extend(aluB, 64) #被操作数valB，转成有符号
            b = self.sign_extend(aluA, 64) #源操作数valA，转成有符号
            if self.ifun == 0: #addq：a + b
                res = a + b
            elif self.ifun == 1: #subq：a - b（注意是 valB - valA）
                res = a - b
            elif self.ifun == 2: #andq：按位与
                res = a & b
            else: #xorq：按位异或
                res = a ^ b

            self.valE = self.uint64(res) #截断成64位无符号，写回寄存器用
            self.CC["ZF"] = 1 if self.valE == 0 else 0 #结果为0则ZF=1
            self.CC["SF"] = (self.valE >> 63) & 1 #取结果最高位作符号位

            sa = (a >> 63) & 1 #a的符号位
            sb = (b >> 63) & 1 #b的符号位
            sr = (res >> 63) & 1 #结果的符号位
            if self.ifun == 0: #add溢出：两操作数同号、结果异号
                self.CC["OF"] = 1 if (sa == sb and sr != sa) else 0
            elif self.ifun == 1: #sub溢出：两操作数异号、结果与a异号
                self.CC["OF"] = 1 if (sa != sb and sr != sa) else 0
            else: #andq/xorq是逻辑运算，不产生溢出
                self.CC["OF"] = 0
        else:
            #非OPq：普通地址/数值计算，直接相加再截断（任务3）
            self.valE = self.uint64(aluB + aluA)

        #条件判断：jXX与cmovXX共用ifun（任务4）
        if self.icode == I_JMP or self.icode == I_RRMOVQ:
            self.Cnd = self.check_cond(self.ifun)
        
        #pass

    def memory_stage(self):
        """
        访存阶段 (Memory)
        任务:
        1. 根据指令类型确定内存访问的地址 (addr)。通常为 valE 或 valA。
        2. 判断是否需要写内存 (I_RMMOVQ, I_PUSHQ, I_CALL)。
           如果是，调用 self.write_mem(addr, 8, value) 将相应的值写入内存。
           注意：不同的指令写入内存的数据不同 (例如 PUSHQ 写入 valA，CALL 写入 valP)。
        3. 判断是否需要读内存 (I_MRMOVQ, I_POPQ, I_RET)。
           如果是，调用 self.read_mem(addr, 8) 读取 8 字节数据，并赋值给 self.valM。
        """
        self.valM = 0
        #先清空上一周期的读出值
        
        # TODO: 请在此处实现访存阶段的完整读写逻辑
         #访存地址（任务1）
        #  写内存 / mrmovq：地址是 valE
        #     rmmovq、mrmovq：valE = valC + valB（有效地址）
        #     pushq、call   ：valE = 旧 %rsp - 8（新栈顶）
        #  popq / ret：地址是 valA（旧 %rsp）
        #     此时 valE 已经是「旧 %rsp + 8」，那是弹出后的新栈指针，不能拿来当地址
        if self.icode == I_POPQ or self.icode == I_RET:
            addr = self.valA
        else:
            addr = self.valE

        #写内存（任务2）
        if self.icode == I_RMMOVQ or self.icode == I_PUSHQ:
            self.write_mem(addr, 8, self.valA) #pushq 写的是压栈前的旧 %rsp（decode 读进 valA）
        elif self.icode == I_CALL:
            self.write_mem(addr, 8, self.valP) #call 压入返回地址 valP

        #读内存（任务3）
        elif self.icode == I_MRMOVQ or self.icode == I_POPQ or self.icode == I_RET:
            self.valM = self.read_mem(addr, 8) #读出的值交给 write_back 写 rA / 更新 PC

        #其余指令（halt/nop/irmovq/rrmovq/OPq/jXX）不访存，valM 保持 0
        
        #pass

    def write_back(self):
        """
        写回阶段 (Write Back)
        任务:
        1. 确定 valE 的目标寄存器 (dstE)。通常为 rB，栈操作时为 %rsp。
           注意：如果是 cmovXX，只有当 self.Cnd 为 True 时，才将结果写回。
        2. 确定 valM 的目标寄存器 (dstM)。通常为 rA。
        3. 如果目标寄存器不是 RNONE，将对应的值 (valE 或 valM) 写入对应的寄存器。
           注意：依据 CS:APP Y86-64 异常栈语义，弹栈到 %rsp 时（如 popq %rsp），
           如果 dstE 和 dstM 同为 %rsp，需确保从内存读出的 valM 能最终覆盖掉运算得出的 valE。
        """
        dstE = RNONE
        dstM = RNONE
        
        # TODO: 请在此处实现寄存器写回的完整逻辑
        #按icode决定写哪个寄存器（任务1、2）
        if self.icode == I_RRMOVQ: #rrmovq/cmovXX：结果写rB
            if self.Cnd: #cmov条件不成立时不写（rrmovq 的 ifun=0，Cnd 恒为真）
                dstE = self.rB
        elif self.icode == I_IRMOVQ or self.icode == I_ALU: #irmovq/OPq：结果写 rB
            dstE = self.rB
        elif self.icode == I_MRMOVQ: #mrmovq：内存读出的valM写rA
            dstM = self.rA
        elif self.icode == I_CALL or self.icode == I_RET or self.icode == I_PUSHQ: #栈指针变了，写回%rsp
            dstE = RSP
        elif self.icode == I_POPQ: #popq：既更新%rsp（valE），又把内存值写rA（valM）
            dstE = RSP
            dstM = self.rA

        #真正写入寄存器文件（任务3）
        if dstE != RNONE:
            self.REG[dstE] = self.uint64(self.valE) #valE截断后写入
        if dstM != RNONE:
            self.REG[dstM] = self.uint64(self.valM) #valM后写：popq %rsp 时它覆盖dstE的结果
        
        #pass

    def update_pc(self):
        """
        更新 PC 阶段 (Update PC)
        任务:
        根据指令类型和条件码决定下一个周期的 PC 值。
        - call 指令：PC 更新为调用目标 (valC)。
        - jXX 指令：当条件成立 (Cnd 为真) 时更新为目标地址 (valC)。
        - ret 指令：PC 更新为从栈中弹出的返回地址 (valM)。
        - 其它默认情况：PC 顺序更新为下一条指令的地址 (valP)。
        """
        # TODO: 请在此处实现 PC 更新逻辑
        if self.icode == I_CALL: #call：跳到绝对目标valC
            self.PC = self.valC
        elif self.icode == I_JMP: #jXX：条件成立才跳，否则顺序执行
            self.PC = self.valC if self.Cnd else self.valP
        elif self.icode == I_RET: #ret：返回到刚从栈里弹出的地址
            self.PC = self.valM
        else: #其余指令（irmovq/rrmovq/cmov/OPq/mrmovq/rmmovq/pushq/popq/nop）顺序执行
            self.PC = self.valP

        self.PC = self.uint64(self.PC) #截断成64位
        
        #pass

    # ---------------- JSON 序列化输出 ----------------
    def dump_state(self):
        """将当前状态转存为字典"""
        mem_dump = {}
        for addr in range(0, self.mem_size, 8):
            val = struct.unpack('<q', self.memory[addr:addr+8])[0]
            if val != 0:
                mem_dump[str(addr)] = val

        state = {
            "CC": dict(self.CC),
            "MEM": mem_dump,
            "PC": self.PC,
            "REG": {self.REG_NAMES[k]: self.to_signed64(v) for k, v in sorted(self.REG.items()) if k != RNONE},
            "STAT": self.STAT
        }
        self.trace.append(state)

    # ---------------- 入口流转 ----------------
    def load_program(self, file_obj):
        """解析器 Parser"""
        for line in file_obj:
            idx = line.find('|')
            code_part = line[:idx].strip() if idx != -1 else line.strip()
            if not code_part: continue
            if ':' in code_part:
                addr_str, data_str = code_part.split(':', 1)
                addr_str, data_str = addr_str.strip(), data_str.strip()
                if addr_str and data_str:
                    addr = int(addr_str, 16)
                    data_bytes = bytes.fromhex(data_str)
                    for i, b in enumerate(data_bytes):
                        if addr + i < len(self.memory):
                            self.memory[addr + i] = b

    def run(self):
        """主循环：时钟步进"""
        while self.STAT == AOK:
            self.fetch()
            if self.STAT != AOK: 
                self.dump_state()
                break
                
            self.decode()
            self.execute()
            self.memory_stage()
            
            self.write_back()
            
            if self.STAT != AOK: 
                self.dump_state()
                break
                
            self.update_pc()
            self.dump_state()
            
        print(json.dumps(self.trace, indent=4))

if __name__ == "__main__":
    sim = Y86Simulator()
    sim.load_program(sys.stdin)
    sim.run()