// PORTUGUÊS //

oi

esse projeto é feito pra rodar em ESP32, especificamente os ESP32 Devkit v1 que dá pra encontrar no aliexpress por preço de banana.

usei mosfets ao3400, uma bateria de 1s com 650mah e 25c, além de 4 motores 8520 e um mpu6050.
recomendo usar diodos schottky e resistores de 220 ohm e 10k ohm. os de 220 ficam entre o pino do esp e o gate do mosfet, e o de 10k entre o pino do esp e do gnd.

os diodos vc põe entre o positivo (bateria/esp) e o drain do mosfet. POR FAVOR NÃO ERRE A POLARIDADE DO DIODO, A FAIXA FICA NO LADO DO POSITIVO.

de preferência, use diodos schottky 1n5819, é o que estou usando aqui.

aproveite e boa sorte montando.
teste por sua conta em risco pq eu não consegui testar a estabilização ainda kkkkkkkk.

// ENGLISH //

hi

this project is built around the ESP32, specifically the ESP32 Devkit v1 that can be found for dirty cheap on aliexpress.

i used ao3400 mosfets, an 1s battery with 650mah capacity and 25c rate, 4 8520 motors and a mpu6050.
i recommend using schottky diodes and 220 ohm / 10k ohm resistors, the 220 ones should be between the esp pin and the mosfet gate pin, and the 10k ones between the esp pin and the gnd pin.

as for the diodes, you put them between the positive (battery/esp) pin and mosfet drain pin. PLEASE DO NOT MISTAKE THE DIODE'S POLARITY. THE STRIPE GOES ON THE POSITIVE SIDE.

you should use 1n5819 diodes, those are the ones im using.

enjoy and good luck building it.
test it by your own risk, since i couldnt check the stabilization yet
