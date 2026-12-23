"""
DEMO-brug: blaastoestel (XIAO) -> PC -> Bittle, via Bluetooth (BLE).

Deze PC-brug doet precies wat de app later moet doen:
  1. verbindt met de BLAZER  (XIAO, naam "Bittle-Adem") en luistert naar zijn berichtjes
  2. verbindt met de HOND    (Bittle, OpenCat-firmware met het v-commando)
  3. als de blazer "S5" stuurt (= 5 stappen) -> stuurt de PC "v5\n" naar de hond -> hond loopt

De blazer stuurt twee soorten berichtjes (zie Testcode_v3_BLE_Stappen.ino):
  "M<getal>"  = live luchtsnelheid in m/s   (bv. "M3.14")  -> tonen we enkel
  "S<getal>"  = eindresultaat, aantal stappen (bv. "S5")   -> doorsturen als "v5" naar de hond

Installeren (eenmalig):   pip install bleak
Draaien:                  python blazer_hond_bridge.py
Stoppen:                  Ctrl+C

Werkt op Windows 10/11 (via de ingebouwde Bluetooth). Zorg dat zowel de XIAO
(met Testcode_v3) als de hond (firmware met v-commando) aan staan.
"""

import asyncio
from bleak import BleakScanner, BleakClient

# --- Nordic UART Service (zelfde UUID bij blazer en hond) ---
SVC_UUID = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
RX_UUID  = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"  # hierheen schrijven we naar de HOND
TX_UUID  = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"  # hier luisteren we naar de BLAZER (notify)

# --- Namen om de twee toestellen uit elkaar te houden ---
BLAZER_NAAM = "Bittle-Adem"   # de naam die de XIAO adverteert (BLEDevice::init("Bittle-Adem"))
HOND_NAAM   = None            # None = automatisch: de hond-firmware noemt zich "<naam>_BLE"
                              # (bv. "Bittle1A2_BLE"). Lukt het automatisch niet, vul hier die
                              # exacte naam in (zie de lijst die het script print) en herstart.

STAP_DUUR_HINT = True         # print een hint zodat je ziet wat er doorgestuurd wordt

# De hond stuurt zijn noot-afstand als "A0"/"A1"/"A2" over BLE (zie camera.h)
ACORN_NAAM = {0: "dichtbij", 1: "midden", 2: "veraf"}


def heeft_nus(adv) -> bool:
    uuids = [u.lower() for u in (adv.service_uuids or [])]
    return SVC_UUID in uuids


def naam_van(dev, adv):
    return dev.name or adv.local_name or ""


async def zoek_toestellen():
    """Scan en vind de blazer en de hond."""
    print("Scannen (8s)... zorg dat blazer en hond aan staan.")
    gevonden = await BleakScanner.discover(timeout=8.0, return_adv=True)

    # Alles tonen, zodat je de hond kan herkennen aan zijn naam
    alles = [(dev, naam_van(dev, adv), heeft_nus(adv)) for dev, adv in gevonden.values()]
    print(f"\nGevonden toestellen ({len(alles)}):")
    for dev, naam, nus in sorted(alles, key=lambda x: (not x[2], x[1].lower())):
        tag = "NUS" if nus else "   "
        print(f"   [{tag}] {(naam or '(naamloos)'):24} {dev.address}")
    print()

    # Blazer: exacte naam "Bittle-Adem"
    blazer = next((d for d, n, _ in alles if n == BLAZER_NAAM), None)

    # Hond kiezen
    hond = None
    if HOND_NAAM:
        hond = next((d for d, n, _ in alles if n == HOND_NAAM), None)
    else:
        # de hond-firmware noemt zich "<naam>_BLE"
        kandidaten = [(d, n) for d, n, _ in alles if n and n != BLAZER_NAAM and n.lower().endswith("_ble")]
        if len(kandidaten) == 1:
            hond = kandidaten[0][0]
        elif len(kandidaten) > 1:
            print("Meerdere mogelijke honden (naam eindigt op _BLE):")
            for d, n in kandidaten:
                print(f"   - {n}  [{d.address}]")
            print("Zet HOND_NAAM bovenaan het script op de juiste naam en herstart.")

    return blazer, hond


async def run():
    blazer, hond = await zoek_toestellen()
    if not blazer:
        print(f"Blazer '{BLAZER_NAAM}' niet gevonden. Staat de XIAO aan met Testcode_v3?")
        return
    if not hond:
        print("Hond niet gevonden/gekozen. Staat de hond aan? (zie HOND_NAAM hierboven)")
        return

    print(f"Blazer: {blazer.name}  [{blazer.address}]")
    print(f"Hond:   {hond.name or '(naamloos)'}  [{hond.address}]")

    async with BleakClient(hond) as hond_client, BleakClient(blazer) as blazer_client:
        print("Verbonden met blazer EN hond. Blaas maar!  (Ctrl+C om te stoppen)")

        async def stuur_naar_hond(stappen: int):
            cmd = f"v{stappen}\n".encode()
            await hond_client.write_gatt_char(RX_UUID, cmd, response=False)
            print(f"   -> hond: v{stappen}  (hond loopt {stappen} stapjes)")

        def op_blazer_bericht(_char, data: bytearray):
            tekst = data.decode(errors="ignore").strip()
            if not tekst:
                return
            soort, waarde = tekst[0], tekst[1:]
            if soort == "S":                       # eindresultaat -> doorsturen
                try:
                    stappen = int(waarde)
                except ValueError:
                    return
                if STAP_DUUR_HINT:
                    print(f"Blazer: {stappen} stappen")
                asyncio.create_task(stuur_naar_hond(stappen))
            elif soort == "M":                     # live m/s -> enkel tonen
                print(f"   live: {waarde} m/s", end="\r")

        def op_hond_bericht(_char, data: bytearray):
            tekst = data.decode(errors="ignore").strip()
            if tekst.startswith("A") and len(tekst) >= 2 and tekst[1].isdigit():
                zone = int(tekst[1])
                print(f"   noot: {ACORN_NAAM.get(zone, '?')} (zone {zone})")

        await blazer_client.start_notify(TX_UUID, op_blazer_bericht)
        await hond_client.start_notify(TX_UUID, op_hond_bericht)   # noot-afstand van de hond

        # blijven draaien tot Ctrl+C
        while hond_client.is_connected and blazer_client.is_connected:
            await asyncio.sleep(1.0)
        print("\nEen van de verbindingen is weggevallen - herstart het script.")


if __name__ == "__main__":
    try:
        asyncio.run(run())
    except KeyboardInterrupt:
        print("\nGestopt.")
