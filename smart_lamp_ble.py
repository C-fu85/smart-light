"""Optional BlueZ BLE peripheral for smart_lamp_pi (apt packages only).

Run on the lamp's main thread: poll() dispatches GLib without blocking.
Each write is one UTF-8 command, no newline required. Read returns status.
"""
import time


SERVICE_UUID = "7c850001-a12b-4d31-9a56-2d34c107b890"
COMMAND_UUID = "7c850002-a12b-4d31-9a56-2d34c107b890"
ROOT = "/org/smartlamp"
PROPERTIES = "org.freedesktop.DBus.Properties"
OBJECT_MANAGER = "org.freedesktop.DBus.ObjectManager"
SERVICE = "org.bluez.GattService1"
CHARACTERISTIC = "org.bluez.GattCharacteristic1"
ADVERTISEMENT = "org.bluez.LEAdvertisement1"


def parse_ble_command(value):
    """Validate an entire write before it can enter the lamp's command queue."""
    from smart_lamp_pi import parse_keyboard_command

    data = bytes(value)
    if not 1 <= len(data) <= 20:
        raise ValueError("Write 1..20 UTF-8 bytes containing one command")
    try:
        text = data.decode("utf-8").strip().lower()
    except UnicodeDecodeError:
        raise ValueError("Command must be UTF-8 text") from None
    if text in ("on", "off"):
        return ("power", text == "on")
    if text == "next":
        return ("cycle", None)
    if text == "status":
        return ("status", None)
    command = parse_keyboard_command(text)
    if command is None or command[0] not in ("preset", "temperature"):
        raise ValueError("Use on, off, 1, 2, 3, 2500..6500, next or status")
    return command


class BLEControl:
    """A writable/readable GATT characteristic and connectable advertisement.

    Registration is asynchronous: synchronous registration would deadlock while
    BlueZ calls GetManagedObjects/GetAll back on this same connection.
    No pairing is required; nearby BLE clients can control the lamp.
    """
    def __init__(self, commands):
        import dbus
        import dbus.service
        from dbus.mainloop.glib import DBusGMainLoop
        from gi.repository import GLib

        self.error = None
        self.ready = False
        self.closed = False
        self.status = b"Starting"
        self.objects = []
        self.context = GLib.MainContext.default()
        self.deadline = time.monotonic() + 15.0
        DBusGMainLoop(set_as_default=True)
        self.bus = dbus.SystemBus(private=True)
        owner = self

        class InvalidCommand(dbus.exceptions.DBusException):
            _dbus_error_name = "org.bluez.Error.Failed"

        class InvalidOffset(dbus.exceptions.DBusException):
            _dbus_error_name = "org.bluez.Error.InvalidOffset"

        class Node(dbus.service.Object):
            def __init__(self, path, interface, properties):
                self.path = dbus.ObjectPath(path)
                self.interface = interface
                self.properties = properties
                super().__init__(owner.bus, self.path)
                owner.objects.append(self)

            @dbus.service.method(PROPERTIES, in_signature="s", out_signature="a{sv}")
            def GetAll(self, interface):
                if interface != self.interface:
                    raise InvalidCommand("Unknown interface")
                return self.properties

        class Application(dbus.service.Object):
            @dbus.service.method(OBJECT_MANAGER, out_signature="a{oa{sa{sv}}}")
            def GetManagedObjects(self):
                return {node.path: {node.interface: node.properties}
                        for node in (owner.service, owner.characteristic)}

        class Command(Node):
            @dbus.service.method(CHARACTERISTIC, in_signature="aya{sv}", out_signature="")
            def WriteValue(self, value, options):
                if options.get("offset", 0) != 0:
                    raise InvalidOffset("Write a complete command at offset 0")
                try:
                    command = parse_ble_command(value)
                except ValueError as exc:
                    raise InvalidCommand(str(exc)) from None
                commands.put(command)
                print(f"BLE 收到：{bytes(value).decode('utf-8').strip()}", flush=True)

            @dbus.service.method(CHARACTERISTIC, in_signature="a{sv}", out_signature="ay")
            def ReadValue(self, options):
                offset = int(options.get("offset", 0))
                if not 0 <= offset <= len(owner.status):
                    raise InvalidOffset("Offset beyond status")
                return dbus.Array(owner.status[offset:], signature="y")

        class Advertisement(Node):
            @dbus.service.method(ADVERTISEMENT, in_signature="", out_signature="")
            def Release(self):
                owner.ready = False
                if not owner.closed:
                    owner.error = RuntimeError("BLE 廣播被系統移除，請重新啟動程式。")

        try:
            manager = dbus.Interface(self.bus.get_object("org.bluez", "/"), OBJECT_MANAGER)
            adapters = manager.GetManagedObjects()
            adapter = next((path for path, interfaces in adapters.items()
                            if "org.bluez.GattManager1" in interfaces
                            and "org.bluez.LEAdvertisingManager1" in interfaces), None)
            if adapter is None:
                raise RuntimeError("找不到支援 BLE GATT/廣播的介面，請啟用藍牙。")
            proxy = self.bus.get_object("org.bluez", adapter)
            dbus.Interface(proxy, PROPERTIES).Set("org.bluez.Adapter1", "Powered", dbus.Boolean(True))
            self.gatt = dbus.Interface(proxy, "org.bluez.GattManager1")
            self.advertising = dbus.Interface(proxy, "org.bluez.LEAdvertisingManager1")
            self.application = Application(self.bus, ROOT)
            self.objects.append(self.application)
            service_path = ROOT + "/service0"
            self.service = Node(service_path, SERVICE, {
                "UUID": SERVICE_UUID, "Primary": dbus.Boolean(True),
                "Includes": dbus.Array([], signature="o"),
            })
            self.characteristic = Command(service_path + "/command", CHARACTERISTIC, {
                "UUID": COMMAND_UUID, "Service": dbus.ObjectPath(service_path),
                "Flags": dbus.Array(["read", "write"], signature="s"),
            })
            self.advertisement = Advertisement(ROOT + "/advertisement0", ADVERTISEMENT, {
                "Type": "peripheral", "LocalName": "SmartLamp",
                "ServiceUUIDs": dbus.Array([SERVICE_UUID], signature="s"),
            })
            self.gatt.RegisterApplication(dbus.ObjectPath(ROOT), {},
                                          reply_handler=self._registered,
                                          error_handler=self._failed)
        except BaseException:
            self.close()
            raise

    def _failed(self, error):
        self.error = RuntimeError(f"BLE 啟動失敗：{error}")

    def _registered(self):
        if not self.closed:
            self.advertising.RegisterAdvertisement(self.advertisement.path, {},
                                                   reply_handler=self._advertised,
                                                   error_handler=self._failed)

    def _advertised(self):
        self.ready = True
        print("BLE 已就緒：請在 iPhone BLE App 連線 SmartLamp。", flush=True)

    def poll(self):
        # Bound work per control cycle, even when a client sends continuously.
        for _ in range(32):
            if not self.context.pending():
                break
            self.context.iteration(False)
        if self.error is not None:
            raise self.error
        if not self.ready and time.monotonic() > self.deadline:
            raise TimeoutError("BLE 註冊逾時；請確認 bluetooth 服務正常並重新啟動。")

    def update_status(self, text):
        self.status = text.encode("ascii", "replace")[:512]

    def close(self):
        if self.closed:
            return
        self.closed = True
        # BlueZ removes both registrations when this private bus disconnects.
        for node in reversed(self.objects):
            node.remove_from_connection()
        self.bus.close()
