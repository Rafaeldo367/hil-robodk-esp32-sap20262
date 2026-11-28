import time
import statistics
import threading
import paho.mqtt.client as mqtt
from robodk import robolink, robomath

# --- 1. CONFIGURACIÓN MQTT ---
BROKER = "broker.hivemq.com"
PORT = 1883
TOPIC_START = "hil/sap20262/cmd/iniciar"
TOPIC_BOX_END = "hil/sap20262/evt/caja_fin"
TOPIC_ACK = "hil/sap20262/ack/salida"
TOPIC_RESET = "hil/sap20262/cmd/reset"

TOTAL_INTENTOS = 10

# --- 2. CONEXIÓN CON ROBODK ---
print("[1/3] Conectando con RoboDK...")
RDK = robolink.Robolink()
robot = RDK.Item('UR10e', robolink.ITEM_TYPE_ROBOT)
tabla_frame = RDK.Item('TableFrame', robolink.ITEM_TYPE_FRAME)
conveyor_frame = RDK.Item('ConveyorReference', robolink.ITEM_TYPE_FRAME)
caja = RDK.Item('Box 1', robolink.ITEM_TYPE_OBJECT)

if not robot.Valid() or not caja.Valid():
    raise Exception("Abre la estación RoboDK1 con UR10e y Box 1 antes de ejecutar main.py")

gripper = robot.Childs()[0]

t_home = RDK.Item('Home1', robolink.ITEM_TYPE_TARGET)
t_safety = RDK.Item('Safety', robolink.ITEM_TYPE_TARGET)
t_pick1 = RDK.Item('Pick1', robolink.ITEM_TYPE_TARGET)
t_approach = RDK.Item('Approach', robolink.ITEM_TYPE_TARGET)
t_drop = RDK.Item('Drop', robolink.ITEM_TYPE_TARGET)
t_put_conv = RDK.Item('Put Conveyor', robolink.ITEM_TYPE_TARGET)
t_get_conv = RDK.Item('Get Conveyor', robolink.ITEM_TYPE_TARGET)

# Detener cualquier script interno previo en RoboDK para evitar conflictos
RDK.Item('RunConveyor').Stop()
RDK.Item('WaitForPart').Stop()

# Guardar pose inicial exacta de Box 1
caja.setParent(tabla_frame)
pose_inicial_caja = caja.Pose()

# --- 3. CONEXIÓN CON HIVEMQ ---
print("[2/3] Conectando con HiveMQ...")
evt_start = threading.Event()
evt_ack = threading.Event()
t_envio = 0.0
t_recepcion = 0.0
resultados = []

def on_connect(client, userdata, flags, reason_code, properties):
    print("[OK] Conectado a HiveMQ Public Broker")
    client.subscribe(TOPIC_START)
    client.subscribe(TOPIC_ACK)

def on_message(client, userdata, msg):
    global t_recepcion
    if msg.topic == TOPIC_START:
        print("   -> Señal START recibida desde ESP32")
        evt_start.set()
    elif msg.topic == TOPIC_ACK:
        t_recepcion = time.perf_counter()
        evt_ack.set()

client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
client.on_connect = on_connect
client.on_message = on_message
client.connect(BROKER, PORT, 60)
client.loop_start()

# Llevar robot a Home1 al iniciar
print("[3/3] Posicionando robot en Home1...")
robot.setFrame(tabla_frame)
robot.MoveJ(t_home)

# --- 4. BUCLE DE 10 INTENTOS ---
for intento in range(1, TOTAL_INTENTOS + 1):
    print(f"\n================ INTENTO {intento}/{TOTAL_INTENTOS} ================")
    print("Esperando pulsador físico en la ESP32...")
    evt_start.clear()
    evt_ack.clear()

    # PASO 1: Esperar pulsador
    evt_start.wait()
    p1_ok = True

    # PASO 2: Pick & Place + Movimiento controlado sobre la banda
    try:
        print("Ejecutando Pick & Place...")
        robot.setFrame(tabla_frame)
        robot.MoveJ(t_safety)
        robot.MoveJ(t_pick1)
        caja.setParentStatic(gripper)
        robot.MoveJ(t_safety)

        robot.MoveJ(t_approach)
        if t_drop.Valid():
            robot.MoveJ(t_drop)

        robot.setFrame(conveyor_frame)
        robot.MoveJ(t_put_conv)
        caja.setParentStatic(conveyor_frame)  # Suelta la caja sobre la banda

        robot.setFrame(tabla_frame)
        robot.MoveJ(t_approach)
        robot.MoveJ(t_home)

        print("Desplazando caja por la banda hasta Get Conveyor...")
        pose_ini = caja.Pose()
        pose_fin = t_get_conv.Pose()
        p0 = pose_ini.Pos()
        p1 = pose_fin.Pos()

        pasos = 40
        for s in range(1, pasos + 1):
            nueva_pose = robomath.Mat(pose_ini)  # <-- ÚNICO CAMBIO AQUÍ
            nueva_pose.setPos([
                p0[0] + (p1[0] - p0[0]) * (s / pasos),
                p0[1] + (p1[1] - p0[1]) * (s / pasos),
                p0[2]
            ])
            caja.setPose(nueva_pose)
            time.sleep(0.03)

        p2_ok = True
        print("[OK] Caja llegó al final de la banda")
    except Exception as e:
        print(f"[ERROR] Fallo en Paso 2: {type(e).__name__} -> {e}")
        p2_ok = False

    # PASO 3: Enviar evento de llegada y medir RTT
    rtt_ms = None
    p4_ok = False
    if p2_ok:
        t_envio = time.perf_counter()
        client.publish(TOPIC_BOX_END, f'{{"ciclo":{intento}}}')
        p4_ok = evt_ack.wait(timeout=4.0)
        if p4_ok:
            rtt_ms = (t_recepcion - t_envio) * 1000.0
            print(f"[OK] Confirmación recibida | RTT: {rtt_ms:.2f} ms")
        else:
            print("[ERROR] Timeout esperando confirmación ACK de la ESP32")

    time.sleep(1.0)  # Tiempo para observar el LED encendido

    # PASO 4: Resetear estación y apagar LED
    caja.setParent(tabla_frame)
    caja.setPose(pose_inicial_caja)
    client.publish(TOPIC_RESET, f'{{"ciclo":{intento}}}')
    print("[OK] Estación reiniciada")

    resultados.append({
        "intento": intento, "p1": p1_ok, "p2": p2_ok, "p4": p4_ok, "rtt_ms": rtt_ms
    })

# --- 5. RESUMEN FINAL ---
confirmados = [r["rtt_ms"] for r in resultados if r["rtt_ms"] is not None]
print("\n================ RESUMEN DE MÉTRICAS ================")
print(f"Porcentaje de éxito: {(len(confirmados)/TOTAL_INTENTOS)*100:.1f}% ({len(confirmados)}/{TOTAL_INTENTOS} confirmados)")
if confirmados:
    print(f"RTT Mínimo:  {min(confirmados):.2f} ms")
    print(f"RTT Mediana: {statistics.median(confirmados):.2f} ms")
    print(f"RTT Máximo:  {max(confirmados):.2f} ms")