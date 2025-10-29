import machine
import time
import struct

# ====================================================================
# === CONFIGURAÇÃO DE HARDWARE (MODIFIQUE AQUI) ===
# ====================================================================

# Defina qual UART você está usando (0 ou 1)
UART_ID = 0

# Defina a taxa de comunicação (Baud Rate)
BAUD_RATE = 9600

# Defina os pinos GPIO para TX e RX da UART
UART_TX_PIN = machine.Pin(0)
UART_RX_PIN = machine.Pin(1)

# Defina o pino de controle de direção (DE/RE) do módulo MAX485
# HIGH (1) = Transmit (DE)
# LOW  (0) = Receive  (RE)
DE_RE_PIN = machine.Pin(3, machine.Pin.OUT)

# ====================================================================
# === CONFIGURAÇÃO DO PROTOCOLO ===
# ====================================================================

# Endereço do dispositivo escravo
SLAVE_ADDRESS = 0x50

# Código de função (baseado no seu 'main.c')
FUNC_TEXT = 0x10

# Intervalo entre as leituras dos sensores
SENSOR_UPDATE_INTERVAL_MS = 2000

# ====================================================================
# === VARIÁVEIS GLOBAIS ===
# ====================================================================
temp_sens1 = 0.0
temp_sens2 = 0.0

# ====================================================================
# === FUNÇÃO DE CRC16 MODBUS ===
# ====================================================================

def modbus_crc16(buf: bytes) -> int:
    """
    Calcula o CRC16 Modbus (polinômio 0xA001) para um buffer de bytes.
    """
    crc = 0xFFFF
    for byte in buf:
        crc ^= byte
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc

# ====================================================================
# === CLASSE MESTRE RS485 ===
# ====================================================================

class RS485_Master:
    """
    Classe para gerenciar a comunicação RS485 como mestre.
    """
    def __init__(self, uart_id, tx_pin, rx_pin, de_re_pin, baud_rate):
        self.de_re = de_re_pin
        self.baud_rate = baud_rate
        
        # Calcula o timeout inter-byte (padrão Modbus RTU 3.5T) em milissegundos
        # (11 bits por caractere: 1 start, 8 data, 1 stop, 1 (espaço))
        char_time_us = (11 * 1_000_000) // self.baud_rate
        self.inter_byte_timeout_us = int(char_time_us * 3.5)
        
        # O timeout_char da UART é em milissegundos
        self.inter_byte_timeout_ms = (self.inter_byte_timeout_us // 1000) + 1
        
        # Garante um timeout mínimo (padrão 1.75ms -> arredondamos para 2ms)
        if self.inter_byte_timeout_ms < 2:
            self.inter_byte_timeout_ms = 2
            
        print(f"RS485: Baud={baud_rate}, Timeout Inter-byte={self.inter_byte_timeout_ms} ms")

        # Inicializa a UART
        self.uart = machine.UART(
            uart_id,
            baudrate=self.baud_rate,
            tx=tx_pin,
            rx=rx_pin,
            bits=8,
            parity=None,
            stop=1
        )
        
        # Inicia em modo Recepção (LOW)
        self._enable_rx()

    def _enable_tx(self):
        """Ativa o modo de Transmissão (DE=HIGH)"""
        self.de_re.value(1)

    def _enable_rx(self):
        """Ativa o modo de Recepção (RE=LOW)"""
        self.de_re.value(0)

    def _calculate_tx_wait_us(self, frame_len):
        """
        Calcula o tempo necessário para enviar todos os bytes fisicamente.
        Isso emula o 'uart_tx_wait_blocking' do C.
        """
        # (11 bits por byte * número de bytes * 1.000.000 us/s) / baud_rate
        return (11 * frame_len * 1_000_000) // self.baud_rate

    def send_request(self, addr: int, func: int, payload: bytes = b'') -> int:
        """
        Monta, calcula o CRC e envia um quadro de requisição.
        Quadro: [addr][func][payload...][crc_lo][crc_hi]
        """
        # Monta o quadro sem o CRC
        frame_no_crc = bytearray([addr, func])
        frame_no_crc.extend(payload)
        
        # Calcula e anexa o CRC
        crc = modbus_crc16(frame_no_crc)
        frame = frame_no_crc
        frame.append(crc & 0xFF)        # CRC Lo
        frame.append((crc >> 8) & 0xFF) # CRC Hi

        # Limpa o buffer de entrada antes de enviar
        if self.uart.any():
            self.uart.read()

        # Envia o quadro
        self._enable_tx()
        self.uart.write(frame)
        
        # Aguarda a transmissão física de todos os bytes
        # É crucial esperar antes de voltar ao modo RX
        tx_wait_us = self._calculate_tx_wait_us(len(frame))
        time.sleep_us(tx_wait_us + 100) # +100us de margem
        
        self._enable_rx()
        
        return len(frame)

    def receive_response(self, initial_timeout_ms: int = 1000, max_len: int = 256) -> bytes | None:
        """
        Aguarda e lê uma resposta do barramento.
        Usa 'timeout_char' para detectar o fim do quadro (silêncio no barramento).
        """
        self._enable_rx()
        
        # Configura os timeouts da UART
        # timeout = espera pelo *primeiro* byte
        # timeout_char = espera *entre* bytes (detecta fim do quadro)
        self.uart.init(timeout=initial_timeout_ms, timeout_char=self.inter_byte_timeout_ms)
        
        response = self.uart.read(max_len)
        return response

# ====================================================================
# === FUNÇÃO DE LÓGICA (Equivalente a request_sensor_and_print) ===
# ====================================================================

def request_sensor(rs485_bus: RS485_Master, sensor_id: int, slave_id: int, function: int):
    """
    Envia uma requisição para um sensor e processa a resposta.
    """
    global temp_sens1, temp_sens2
    
    payload = bytes([sensor_id]) # 0x01 ou 0x02
    
    print(f"Mestre: Enviando pedido sensor 0x{sensor_id:02X} para escravo 0x{slave_id:02X}...")
    
    try:
        # Envia a requisição
        rs485_bus.send_request(slave_id, function, payload)
        
        # Aguarda a resposta
        response = rs485_bus.receive_response(1000) # Espera 1s pelo primeiro byte
        
        # --- Processamento da Resposta ---
        
        if response is None:
            print("Mestre: Timeout esperando resposta.\n")
            return
            
        if len(response) < 4:
            print(f"Mestre: Resposta muito curta ({len(response)} bytes).\n")
            return

        # Validação do CRC
        crc_frame = (response[-1] << 8) | response[-2]
        crc_calc = modbus_crc16(response[:-2])

        if crc_frame != crc_calc:
            print(f"Mestre: CRC inválido! Recebido=0x{crc_frame:04X} Calculado=0x{crc_calc:04X}\n")
            return
            
        # Extração do Payload (restando 2 bytes de CRC)
        payload_data = response[2:-2]
        
        if not payload_data:
            print("Mestre: Resposta OK, mas sem payload.\n")
            return

        # Tenta decodificar o payload como texto (baseado no seu código C)
        try:
            payload_str = payload_data.decode('utf-8')
            print(f'Mestre: Recebeu -> "{payload_str}"')
            
            # Tenta extrair os dados ("Sensor 1 - 25.5C")
            parts = payload_str.split(' ')
            if len(parts) == 4 and parts[0] == 'Sensor' and parts[2] == '-':
                sensor_num = int(parts[1])
                temp_val = float(parts[3][:-1]) # Remove o 'C'
                
                if sensor_num == 1:
                    temp_sens1 = temp_val
                    print(f"==> Sensor 1 atualizado: {temp_sens1:.2f} C\n")
                elif sensor_num == 2:
                    temp_sens2 = temp_val
                    print(f"==> Sensor 2 atualizado: {temp_sens2:.2f} C\n")
                else:
                    print(f"Sensor desconhecido: {sensor_num}\n")
            else:
                print("Falha ao extrair dados do payload (formato inesperado).\n")
                
        except UnicodeError:
            print(f"Mestre: Recebeu payload, mas não é texto (HEX: {response.hex()})\n")
            
    except Exception as e:
        print(f"Erro durante comunicação: {e}\n")


# ====================================================================
# === LOOP PRINCIPAL ===
# ====================================================================

def main():
    print("==================================")
    print("Mestre RS485 (MicroPython) Iniciando...")
    print("==================================")

    # Inicializa o barramento
    rs485_bus = RS485_Master(
        uart_id=UART_ID,
        tx_pin=UART_TX_PIN,
        rx_pin=UART_RX_PIN,
        de_re_pin=DE_RE_PIN,
        baud_rate=BAUD_RATE
    )

    while True:
        # 1) Requisita Sensor 1 (ID 0x01)
        request_sensor(
            rs485_bus=rs485_bus,
            sensor_id=0x01,
            slave_id=SLAVE_ADDRESS,
            function=FUNC_TEXT
        )
        
        time.sleep_ms(50) # Pausa curta entre requisições

        # 2) Requisita Sensor 2 (ID 0x02)
        request_sensor(
            rs485_bus=rs485_bus,
            sensor_id=0x02,
            slave_id=SLAVE_ADDRESS,
            function=FUNC_TEXT
        )
        
        # Espera o intervalo principal
        print(f"--- Aguardando {SENSOR_UPDATE_INTERVAL_MS / 1000:.1f} segundos ---")
        time.sleep_ms(SENSOR_UPDATE_INTERVAL_MS)

# Executa o programa principal
if __name__ == "__main__":
    main()