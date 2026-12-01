# Praca_Inz

# Raspberry pi

Installacja wymaganych paczek
```
pip install pillow

pip install pyserial
```

Uruchamianie:
```
python simple_arrow.py
```

# Reflector & Initiator

Build
```
west build -p always -b xiao_nrf54l15/nrf54l15/cpuapp
```

Flash
```
west flash
```

# Zasoby zewnetrzne zawarte w repozytorium

Praca_Inz\Raspberry pi\waveshare_epd (https://github.com/waveshareteam/e-Paper/tree/master/RaspberryPi_JetsonNano/python/lib/waveshare_epd)

Praca_Inz\Initiator (https://github.com/nrfconnect/sdk-nrf/blob/main/samples/bluetooth/channel_sounding/ras_initiator)

Praca_Inz\Reflector (https://github.com/nrfconnect/sdk-nrf/tree/main/samples/bluetooth/channel_sounding/ras_reflector)