import ctypes, sys
X = ctypes.CDLL('libX11.so.6')
X.XOpenDisplay.restype = ctypes.c_void_p
X.XInternAtom.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int]; X.XInternAtom.restype = ctypes.c_ulong
X.XDefaultRootWindow.argtypes = [ctypes.c_void_p]; X.XDefaultRootWindow.restype = ctypes.c_ulong
class CM(ctypes.Structure):
    _fields_ = [('type', ctypes.c_int), ('serial', ctypes.c_ulong), ('send_event', ctypes.c_int), ('display', ctypes.c_void_p),
                ('window', ctypes.c_ulong), ('message_type', ctypes.c_ulong), ('format', ctypes.c_int), ('l', ctypes.c_long * 5)]
class EV(ctypes.Union):
    _fields_ = [('cm', CM), ('pad', ctypes.c_long * 24)]
d = X.XOpenDisplay(None); win = int(sys.argv[1], 16)
e = EV(); e.cm.type = 33; e.cm.send_event = 1; e.cm.display = d; e.cm.window = win
e.cm.message_type = X.XInternAtom(d, b'_NET_WM_STATE', 0); e.cm.format = 32
e.cm.l[0] = 1; e.cm.l[1] = X.XInternAtom(d, b'_NET_WM_STATE_ABOVE', 0); e.cm.l[2] = 0; e.cm.l[3] = 1
X.XSendEvent.argtypes = [ctypes.c_void_p, ctypes.c_ulong, ctypes.c_int, ctypes.c_long, ctypes.c_void_p]
X.XSendEvent(d, X.XDefaultRootWindow(d), 0, (1 << 20) | (1 << 19), ctypes.byref(e)); X.XFlush(ctypes.c_void_p(d))
