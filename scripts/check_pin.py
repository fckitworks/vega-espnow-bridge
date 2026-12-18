Import("env")

pin = env.subst("${sysenv.VEGA_PIN}")
if not pin:
    print("WARNING: VEGA_PIN is empty; the sender will build but refuse to authenticate.")
elif not (1 <= len(pin) <= 16) or any(ord(c) < 0x20 or ord(c) > 0x7E for c in pin):
    raise SystemExit("VEGA_PIN must be 1..16 printable ASCII characters")
else:
    print("VEGA_PIN provided (%d chars, hidden)" % len(pin))
