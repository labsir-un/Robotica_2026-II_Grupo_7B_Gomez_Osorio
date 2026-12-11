'SPEL+
'Jump Z_0 mover desplazando a z en 0 como un "brinco de a a b"
'Go -> moveJ
'Move -> moveL
'Velocidades maximas T3-401S: J1+J2 3700 mm/s; J3 (Z) 1000 mm/s; J4 (U) 2600 deg/s
'Accel %
Global Integer rutaA(30), rutaB(30)
Global Integer puesto, idx, i
Global Boolean primerSalto

Function main
    Motor On
    Power High
    Accel 100, 100
    Speed 100
    AccelS 200, 200   'aceleracion baja para no golpear el huevo
    SpeedS 50         'velocidad lineal en mm/s al bajar y subir
    On DO_09         'arrancamos con la ventosa apagada
    Home

    Call CargarRutas
    Pallet 1, Origen, PuntoX, PuntoY, 6, 5
    primerSalto = True

    '58 transferencias (29 saltos por huevo) intercalando huevo A (par) y B (impar)
    For puesto = 0 To 57
        If (puesto Mod 2) = 0 Then
            idx = puesto / 2
            Call MoverHuevo(rutaA(idx), rutaA(idx + 1))
        Else
            idx = (puesto - 1) / 2
            Call MoverHuevo(rutaB(idx), rutaB(idx + 1))
        EndIf
    Next

    On DO_09
    Home
Fend

Function CargarRutas
    String tokA$(35), tokB$(35)

    'rutas cerradas de 30 casillas (desfasadas 17 pasos para no colisionar)
    ParseStr "1,14,25,21,29,18,5,16,27,19,8,4,12,23,10,6,17,30,22,26,13,2,15,7,3,11,24,28,20,9", tokA$(), ","
    ParseStr "30,22,26,13,2,15,7,3,11,24,28,20,9,1,14,25,21,29,18,5,16,27,19,8,4,12,23,10,6,17", tokB$(), ","

    For i = 0 To 29
        rutaA(i) = Int(Val(tokA$(i)))
        rutaB(i) = Int(Val(tokB$(i)))
    Next
Fend

Function MoverHuevo(origenIdx As Integer, destinoIdx As Integer)
    'se acerca 20 mm arriba del origen
    If primerSalto = True Then
        Jump Pallet(1, origenIdx) +Z(20) LimZ 0
        primerSalto = False
    Else
        Jump Pallet(1, origenIdx) +Z(20) LimZ -20
    EndIf

    'baja, prende vacio y espera confirmacion en DI_09
    Move Pallet(1, origenIdx)
    Off DO_09
    Wait Sw(DI_09) = On, 1.0

    'levanta y salta encima del destino
    Move Pallet(1, origenIdx) +Z(20)
    Jump Pallet(1, destinoIdx) +Z(20) LimZ -20

    'deja el huevo y espera a que suelte el vacio
    Move Pallet(1, destinoIdx)
    On DO_09
    Wait Sw(DI_09) = Off, 1.0
    Wait 0.3

    'sube en vertical antes de ir por el otro
    Move Pallet(1, destinoIdx) +Z(20)
Fend
