# encoding:utf-8
import math

from dronekit import connect, ardupilotmega, SystemStatus, GPSInfo, VehicleMode, LocationGlobalRelative
import time
from pymavlink import mavutil
from tespit import *



class BaseUAV(object):
    
    def __init__(self, ids, port):
        
        self.id = ids
        self.port = port

    def arm_and_takeoff(self, aTargetAltitude):

        while not connected_iha.is_armable and not connected_iha2.is_armable and not connected_iha3.is_armable and not connected_iha4.is_armable and not connected_iha5.is_armable:
            print(" Araclarin baglanilmasi bekleniyor...")
            time.sleep(1)

        print("Motorlar arm ediliyor...")
        connected_iha.mode = VehicleMode("GUIDED")
        connected_iha2.mode = VehicleMode("GUIDED")
        connected_iha3.mode = VehicleMode("GUIDED")
        connected_iha4.mode = VehicleMode("GUIDED")
        connected_iha5.mode = VehicleMode("GUIDED")

        
        connected_iha.armed = True
        connected_iha2.armed = True
        connected_iha3.armed= True
        connected_iha4.armed= True
        connected_iha5.armed= True


        while not connected_iha.armed and not connected_iha2.armed and not connected_iha3.armed and not connected_iha4.armed and not connected_iha5.armed:
            print(" Arm için bekleniyor....")
            time.sleep(1)

        print("Kalkis Basliyor...!")
        connected_iha.simple_takeoff(aTargetAltitude)
        connected_iha2.simple_takeoff(aTargetAltitude)
        connected_iha3.simple_takeoff(aTargetAltitude)
        connected_iha4.simple_takeoff(aTargetAltitude)
        connected_iha5.simple_takeoff(aTargetAltitude)

        while True:
            print(" Altitude iha1 : ", connected_iha.location.global_relative_frame.alt)
            print(" Altitude iha2 : ", connected_iha2.location.global_relative_frame.alt)
            print(" Altitude iha3 : ", connected_iha3.location.global_relative_frame.alt)
            print(" Altitude iha4 : ", connected_iha4.location.global_relative_frame.alt)
            print(" Altitude iha5 : ", connected_iha5.location.global_relative_frame.alt)


            print("--------------------------------- \n")
            if connected_iha.location.global_relative_frame.alt >= aTargetAltitude * 0.95 \
                 and connected_iha2.location.global_relative_frame.alt >= (aTargetAltitude) * 0.95  \
                     and connected_iha3.location.global_relative_frame.alt >= (aTargetAltitude) *0.95 \
                         and connected_iha4.location.global_relative_frame.alt >= (aTargetAltitude) * 0.95 \
                             and connected_iha5.location.global_relative_frame.alt >= (aTargetAltitude) * 0.95:
                print("Yukseklige ulasildi")
                break
            time.sleep(1)

    


iha = BaseUAV(1, "127.0.0.1:14550")
iha2 = BaseUAV(2, "127.0.0.1:14560")
iha3 = BaseUAV(3,"127.0.0.1:14570")
iha4 = BaseUAV(4,"127.0.0.1:14580")
iha5 = BaseUAV(5,"127.0.0.1:14590")
nesne = YuzTespit()
print("iha1 id :", iha.id)
print("iha2 id :", iha2.id)
print("iha3 id :", iha3.id)
print("iha4 id :", iha4.id)
print("iha5 id :", iha5.id)
print("\t")
print("iha1 port : ", iha.port)
print("iha2 port : ", iha2.port)
print("iha3 port : ", iha3.port)
print("iha4 port : ", iha4.port)
print("iha5 port : ", iha5.port)

connected_iha = connect(iha.port, wait_ready=True, source_system=iha.id)
connected_iha2 = connect(iha2.port, wait_ready=True, source_system=iha2.id)
connected_iha3 = connect(iha3.port, wait_ready=True, source_system=iha3.id)
connected_iha4 = connect(iha4.port, wait_ready=True,source_system=iha4.id)
connected_iha5 = connect(iha5.port, wait_ready=True,source_system=iha5.id)
#connected_iha4 = connect(iha4.port, wait_ready=True, source_system=iha4.id)

yukseklik = 55
iha.arm_and_takeoff(yukseklik)
time.sleep(5)
nnewLoc2  = LocationGlobalRelative(connected_iha2.location.global_relative_frame.lat, connected_iha2.location.global_relative_frame.lon, yukseklik+1)
nnewLoc3  = LocationGlobalRelative(connected_iha3.location.global_relative_frame.lat, connected_iha3.location.global_relative_frame.lon, yukseklik-1)
nnewLoc4  = LocationGlobalRelative(connected_iha4.location.global_relative_frame.lat, connected_iha4.location.global_relative_frame.lon, yukseklik+2)
nnewLoc5 = LocationGlobalRelative(connected_iha5.location.global_relative_frame.lat, connected_iha5.location.global_relative_frame.lon, yukseklik-2)


connected_iha2.simple_goto(nnewLoc2)
connected_iha3.simple_goto(nnewLoc3)
connected_iha4.simple_goto(nnewLoc4)
connected_iha5.simple_goto(nnewLoc5)





def pozisyon(posx, posy, yaw_rate, posz, iha):
    msg = iha.message_factory.set_position_target_local_ned_encode(
        0,
        0, 0,
        mavutil.mavlink.MAV_FRAME_LOCAL_NED,
        0b0000011111111000,
        posx, posy, posz,  # pozisyonlar(metre)
        0, 0, 0,  # hizlar(metre/s)
        0, 0, 0,  # akselarasyon(fonksiyonsuz)
        0, math.radians(yaw_rate))  # yaw,yaw_rate(rad,rad/s)

    iha.send_mavlink(msg)


print("\n Home location iha1 : %s" % connected_iha.home_location)
LocationGlobal = connected_iha.home_location


def get_distance_metres(aLocation1, aLocation2):
    dlat = aLocation2.lat - aLocation1.lat
    dlong = aLocation2.lon - aLocation1.lon
    return math.sqrt((dlat * dlat) + (dlong * dlong)) * 1.113195e5


def get_location_metres(original_location, dNorth, dEast):
    earth_radius = 6378137.0  
    
    dLat = dNorth / earth_radius
    dLon = dEast / (earth_radius * math.cos(math.pi * original_location.lat / 180))

    
    newlat = original_location.lat + (dLat * 180 / math.pi)
    newlon = original_location.lon + (dLon * 180 / math.pi)
    if type(original_location) is LocationGlobal:
        targetlocation = LocationGlobal(newlat, newlon, original_location.alt)
    elif type(original_location) is LocationGlobalRelative:
        targetlocation = LocationGlobalRelative(newlat, newlon, original_location.alt)
    else:
        raise Exception("Invalid Location object passed")

    return targetlocation;



def goto_iha1(dNorth, dEast):
    gotoFunction = connected_iha.simple_goto
    currentLocation = connected_iha.location.global_relative_frame
    targetLocation = get_location_metres(currentLocation, dNorth, dEast)
    targetDistance = get_distance_metres(currentLocation, targetLocation)
    gotoFunction(targetLocation)

    while connected_iha.mode.name == "GUIDED":  
        remainingDistance = get_distance_metres(connected_iha.location.global_frame, targetLocation)
        print("iha1 Hedefe Olan Mesafe : ", remainingDistance)
        if remainingDistance <= targetDistance * 0.01:  
            print("iha1 hedefe ulasti")
            break;
        time.sleep(2)


def goto_iha2(dNorth, dEast):
    gotoFunction = connected_iha2.simple_goto
    currentLocation = connected_iha2.location.global_relative_frame
    targetLocation = get_location_metres(currentLocation, dNorth, dEast)
    targetDistance = get_distance_metres(currentLocation, targetLocation)
    gotoFunction(targetLocation)

    while connected_iha2.mode.name == "GUIDED": 
        remainingDistance = get_distance_metres(connected_iha2.location.global_frame, targetLocation)
        print("iha2 Hedefe Olan Mesafe : ", remainingDistance)
        if remainingDistance <= targetDistance * 0.9:  
            print("iha2 hedefe ulasti")
            break;
        time.sleep(2)

def condition_yaw(heading, relative=False):
    if relative:
        is_relative=1 
    else:
        is_relative=0 
    msg = connected_iha2.message_factory.command_long_encode(
        0, 0,    
        mavutil.mavlink.MAV_CMD_CONDITION_YAW,
        0, 
        heading,    # param 1, yaw in degrees
        0,          # param 2, yaw speed deg/s
        1,          # param 3, direction -1 ccw, 1 cw
        is_relative, # param 4, relative offset 1, absolute angle 0
        0, 0, 0)    # param 5 ~ 7 not used
    
    connected_iha2.send_mavlink(msg)

def set_roi(location):
    
    msg = connected_iha2.message_factory.command_long_encode(
        0, 0,    # target system, target component
        mavutil.mavlink.MAV_CMD_DO_SET_ROI, #command
        0, #confirmation
        0, 0, 0, 0, #params 1-4
        location.lat,
        location.lon,
        location.alt
        )
    
    connected_iha2.send_mavlink(msg)    

def velocity(velocity_x, velocity_y,yaw_rate,velocity_z, connected_iha2):
	msg = connected_iha2.message_factory.set_position_target_local_ned_encode(
          0,
          0, 0,
          mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED, 
          0b0000011111000111,
          0, 0, 0, 
          velocity_x, velocity_y, velocity_z,
          0, 0, 0,
          0, math.radians(yaw_rate))

        connected_iha2.send_mavlink(msg)

def rotate_90():
        print("[*] 90 derece donus yapıldı")
        newLoc_1 = LocationGlobalRelative(connected_iha.location.global_relative_frame.lat,
                                          connected_iha3.location.global_relative_frame.lon,
                                          connected_iha2.location.global_relative_frame.alt)
        newLoc_2 = LocationGlobalRelative((connected_iha.location.global_relative_frame.lat -
                                           connected_iha2.location.global_relative_frame.lat) +
                                          connected_iha.location.global_relative_frame.lat,
                                          connected_iha3.location.global_relative_frame.lon,
                                          connected_iha3.location.global_relative_frame.alt)
        newLoc_3 = LocationGlobalRelative(connected_iha5.location.global_relative_frame.lat,
                                          connected_iha5.location.global_relative_frame.lon,
                                          connected_iha4.location.global_relative_frame.alt)
        newLoc_4 = LocationGlobalRelative((connected_iha.location.global_relative_frame.lat -
                                           connected_iha4.location.global_relative_frame.lat) +
                                          connected_iha.location.global_relative_frame.lat,
                                          connected_iha5.location.global_relative_frame.lon,
                                          connected_iha5.location.global_relative_frame.alt)
        connected_iha2.simple_goto(newLoc_1)
        connected_iha3.simple_goto(newLoc_2)
        connected_iha4.simple_goto(newLoc_3)
        connected_iha5.simple_goto(newLoc_4)

        print("Guncel konum bilgileri:")
        print("-------------------------")
        print("İHA0 newLoc: ",connected_iha.location.global_relative_frame)
        print("İHA1 newLoc: ",newLoc_1)
        print("İHA2 newLoc: ",newLoc_2)
        print("İHA3 newLoc: ",newLoc_3)
        print("İHA4 newLoc: ",newLoc_4)

def rotate_45():
        newLoc_1=LocationGlobalRelative(connected_iha2.location.global_relative_frame.lat,
                                        connected_iha.location.global_relative_frame.lon,
                                        connected_iha2.location.global_relative_frame.alt)
        newLoc_2=LocationGlobalRelative(connected_iha.location.global_relative_frame.lat,
                                        connected_iha3.location.global_relative_frame.lon,
                                        connected_iha3.location.global_relative_frame.alt)
        newLoc_3=LocationGlobalRelative(connected_iha4.location.global_relative_frame.lat,
                                        connected_iha.location.global_relative_frame.lon,
                                        connected_iha4.location.global_relative_frame.alt)
        newLoc_4=LocationGlobalRelative(connected_iha.location.global_relative_frame.lat,
                                        connected_iha5.location.global_relative_frame.lon,
                                        connected_iha5.location.global_relative_frame.alt)
        connected_iha2.simple_goto(newLoc_1)
        connected_iha3.simple_goto(newLoc_2)
        connected_iha4.simple_goto(newLoc_3)
        connected_iha5.simple_goto(newLoc_4)

        print("Guncel konum bilgileri:")
        print("-------------------------")
        print("İHA0 newLoc: ",connected_iha.location.global_relative_frame)
        print("İHA1 newLoc: ",newLoc_1)
        print("İHA2 newLoc: ",newLoc_2)
        print("İHA3 newLoc: ",newLoc_3)
        print("İHA4 newLoc: ",newLoc_4)
        print("rotasyon uygulaniyor...")

def rotate_22_5():
        newLoc_1 = LocationGlobalRelative(connected_iha2.location.global_relative_frame.lat,
                                          (connected_iha.location.global_relative_frame.lon -
                                           connected_iha2.location.global_relative_frame.lon) / 2 + connected_iha2.location.global_relative_frame.lon,
                                          connected_iha2.location.global_relative_frame.alt)
        newLoc_2 = LocationGlobalRelative((connected_iha.location.global_relative_frame.lat -
                                           connected_iha3.location.global_relative_frame.lat) / 2 + connected_iha3.location.global_relative_frame.lat,
                                          connected_iha3.location.global_relative_frame.lon,
                                          connected_iha3.location.global_relative_frame.alt)
        newLoc_3 = LocationGlobalRelative(connected_iha4.location.global_relative_frame.lat,
                                          (connected_iha.location.global_relative_frame.lon -
                                           connected_iha4.location.global_relative_frame.lon) / 2 + connected_iha4.location.global_relative_frame.lon,
                                          connected_iha4.location.global_relative_frame.alt)
        newLoc_4 = LocationGlobalRelative((connected_iha.location.global_relative_frame.lat -
                                           connected_iha5.location.global_relative_frame.lat) / 2 + connected_iha5.location.global_relative_frame.lat,
                                          connected_iha5.location.global_relative_frame.lon,
                                          connected_iha5.location.global_relative_frame.alt)
        connected_iha2.simple_goto(newLoc_1)
        connected_iha3.simple_goto(newLoc_2)
        connected_iha4.simple_goto(newLoc_3)
        connected_iha5.simple_goto(newLoc_4)

        print("Guncel konum bilgileri:")
        print("-------------------------")
        print("İHA0 newLoc: ",connected_iha.location.global_relative_frame)
        print("İHA1 newLoc: ",newLoc_1)
        print("İHA2 newLoc: ",newLoc_2)
        print("İHA3 newLoc: ",newLoc_3)
        print("İHA4 newLoc: ",newLoc_4)


def ileri_hareket_etme(deger,yukseklik):
    anlik_u_bx1 = str(connected_iha.location.global_relative_frame.lon) #drone1 'nin lon(x) ekseninde anlik degeri
    anlik_u_by1 = str(connected_iha.location.global_relative_frame.lat) #drone1 'nin lat(y) ekseninde anlik degeri

    anlik_u_bx2 = str(connected_iha2.location.global_relative_frame.lon) #drone2 'nin lon(x) ekseninde anlik degeri
    anlik_u_by2 = str(connected_iha2.location.global_relative_frame.lat) #drone2 'nin lat(y) ekseninde anlik degeri
    
    anlik_u_bx3 = str(connected_iha3.location.global_relative_frame.lon) #drone3 'un lon(x) ekseninde anlik degeri
    anlik_u_by3 = str(connected_iha3.location.global_relative_frame.lat) #drone3 'un lat(y) ekseninde anlik degeri

    anlik_u_bx4 = str(connected_iha4.location.global_relative_frame.lon) #drone4 'un lon(x) ekseninde anlik degeri
    anlik_u_by4 = str(connected_iha4.location.global_relative_frame.lat)  # drone4 'un lat(y) ekseninde anlik degeri

    anlik_u_bx5 = str(connected_iha5.location.global_relative_frame.lon) #drone5 'nin lon(x) ekseninde anlik degeri
    anlik_u_by5 = str(connected_iha5.location.global_relative_frame.lat) #drone5 'nin lat(y) ekseninde anlik degeri

    anlik_u_bx1 = anlik_u_bx1.replace("149.","")
    anlik_u_bx2 = anlik_u_bx2.replace("149.","")
    anlik_u_bx3 = anlik_u_bx3.replace("149.","")
    anlik_u_bx4 = anlik_u_bx4.replace("149.","")
    anlik_u_bx5 = anlik_u_bx5.replace("149.","")

    anlik_u_by1 = anlik_u_by1.replace("-35.","")
    anlik_u_by2 = anlik_u_by2.replace("-35.","")
    anlik_u_by3 = anlik_u_by3.replace("-35.","")
    anlik_u_by4 = anlik_u_by4.replace("-35.","")
    anlik_u_by5 = anlik_u_by5.replace("-35.","")


    if len(anlik_u_bx1) ==7:
        anlik_u_bx1 = anlik_u_bx1[:6]

    if len(anlik_u_bx2) ==7:
        anlik_u_bx2 = anlik_u_bx2[:6]

    if len(anlik_u_bx3) ==7:
        anlik_u_bx3 = anlik_u_bx3[:6]

    if len(anlik_u_bx4) == 7:
        anlik_u_bx4 = anlik_u_bx4[:6]
    
    if len(anlik_u_bx5) ==7:
        anlik_u_bx5 = anlik_u_bx5[:6]
        
    if len(anlik_u_by1) ==7:
        anlik_u_by1 = anlik_u_by1[:6]

    if len(anlik_u_by2) ==7:
        anlik_u_by2 = anlik_u_by2[:6]

    if len(anlik_u_by3) ==7:
        anlik_u_by3 = anlik_u_by3[:6]

    if len(anlik_u_by4) ==7:
        anlik_u_by4 = anlik_u_by4[:6]
    
    if len(anlik_u_by5) ==7:
        anlik_u_by5 = anlik_u_by5[:6]



        
    x_drone1 = connected_iha.location.global_relative_frame.lon
    x_drone2 = connected_iha2.location.global_relative_frame.lon
    x_drone3 = connected_iha3.location.global_relative_frame.lon         #hareket oncesi x konumlari belirleniyor
    x_drone4 = connected_iha4.location.global_relative_frame.lon
    x_drone5 = connected_iha5.location.global_relative_frame.lon

    y_drone1 = int(anlik_u_by1) - deger   # parcalanmis drone1 anlik y koordinatina deger eklenildi
    y_drone2 = int(anlik_u_by2) - deger
    y_drone3 = int(anlik_u_by3) - deger
    y_drone4 = int(anlik_u_by4) - deger
    y_drone5 = int(anlik_u_by5) - deger    

    y_drone1 = str(y_drone1)
    y_drone1 = ("-35.") + y_drone1
    y_drone1 = float(y_drone1)

    y_drone2 = str(y_drone2)
    y_drone2 = ("-35.") + y_drone2
    y_drone2 = float(y_drone2)
    
    y_drone3 = str(y_drone3)
    y_drone3 = ("-35.") + y_drone3
    y_drone3 = float(y_drone3)

    y_drone4 = str(y_drone4)
    y_drone4 = ("-35.") + y_drone4
    y_drone4 = float(y_drone4)

    y_drone5 = str(y_drone5)
    y_drone5 = ("-35.") + y_drone5
    y_drone5 = float(y_drone5)

    next_newLoc = LocationGlobalRelative(y_drone1,x_drone1, yukseklik)
    next_newLoc2 = LocationGlobalRelative(y_drone2,x_drone2, yukseklik)
    next_newLoc3 = LocationGlobalRelative(y_drone3,x_drone3, yukseklik)
    next_newLoc4 = LocationGlobalRelative(y_drone4,x_drone4, yukseklik)
    next_newLoc5 = LocationGlobalRelative(y_drone5,x_drone5, yukseklik)


    connected_iha.simple_goto(next_newLoc)
    connected_iha2.simple_goto(next_newLoc2)
    connected_iha3.simple_goto(next_newLoc3)
    connected_iha4.simple_goto(next_newLoc4)
    connected_iha5.simple_goto(next_newLoc5)

    print("Suru {} metre ilerliyor...".format(deger))
    time.sleep(14)

def hedefe_git(lat,lon,alt):
    
    if nesne.sinyal ==0:
        print("tespit yok")
        lon2= str(lon)
        lon2 = lon2.replace("149.","")
        lon2 = int(lon2) - 2

        lon3 = str(lon)
        lon3 = lon3.replace("149.","")
        lon3 = int(lon3) + 2

        lon4 = str(lon)
        lon4 = lon4.replace("149.","")
        lon4 = int(lon4) - 4

        lon5 = str(lon)
        lon5 = lon5.replace("149.","")
        lon5 = int(lon5) + 4


        lon2 = str(lon2)
        lon2 = ("149.") + lon2
        lon2 = float(lon2)

        lon3 = str(lon3)
        lon3 = ("149.") + lon3
        lon3 = float(lon3)

        lon4 = str(lon4)
        lon4 = ("149.") + lon4
        lon4 = float(lon4)

        lon5 = str(lon5)
        lon5 = ("149.") + lon5
        lon5 = float(lon5)

        nnext_newLoc = LocationGlobalRelative(lat,lon, alt)
        nnext_newLoc2 = LocationGlobalRelative(lat,lon2, alt)
        nnext_newLoc3 = LocationGlobalRelative(lat,lon3, alt)
        nnext_newLoc4 = LocationGlobalRelative(lat,lon4, alt)
        nnext_newLoc5 = LocationGlobalRelative(lat,lon5, alt)

        print("hareket bilgileri \t")
        print("iha1:%s"%nnext_newLoc)
        print("iha2:%s"%nnext_newLoc2)
        print("iha3:%s"%nnext_newLoc3)
        print("iha4:%s"%nnext_newLoc4)
        print("iha5:%s"%nnext_newLoc5)

        connected_iha.simple_goto(nnext_newLoc)
        connected_iha2.simple_goto(nnext_newLoc2)
        connected_iha3.simple_goto(nnext_newLoc3)
        connected_iha4.simple_goto(nnext_newLoc4)
        connected_iha5.simple_goto(nnext_newLoc5)
            
        currentLocation = connected_iha5.location.global_relative_frame
        targetDistance = get_distance_metres(currentLocation, nnext_newLoc5)
        if targetDistance >3:
            while connected_iha5.mode.name == "GUIDED":  
                remainingDistance = get_distance_metres(connected_iha5.location.global_frame, nnext_newLoc5)
                print("(SURU) Hedefe Olan Mesafe : ", remainingDistance)
                if remainingDistance <= targetDistance * 0.1:  
                    print("SURU hedefe ulasti")
                    break;
                time.sleep(2)
            
        time.sleep(15)
    else:
        
        # Engelden kaçınma algoritmasının uygulandığı yer...  -pixel bilgisi gelicek
        anlik_u_bx1 = str(connected_iha.location.global_relative_frame.lon) #drone1 'nin lon(x) ekseninde anlik degeri
        anlik_u_by1 = str(connected_iha.location.global_relative_frame.lat) #drone1 'nin lat(y) ekseninde anlik degeri

        anlik_u_bx2 = str(connected_iha2.location.global_relative_frame.lon) #drone2 'nin lon(x) ekseninde anlik degeri
        anlik_u_by2 = str(connected_iha2.location.global_relative_frame.lat) #drone2 'nin lat(y) ekseninde anlik degeri
        
        anlik_u_bx3 = str(connected_iha3.location.global_relative_frame.lon) #drone3 'un lon(x) ekseninde anlik degeri
        anlik_u_by3 = str(connected_iha3.location.global_relative_frame.lat) #drone3 'un lat(y) ekseninde anlik degeri

        anlik_u_bx4 = str(connected_iha4.location.global_relative_frame.lon) #drone4 'un lon(x) ekseninde anlik degeri
        anlik_u_by4 = str(connected_iha4.location.global_relative_frame.lat)  # drone4 'un lat(y) ekseninde anlik degeri

        anlik_u_bx5 = str(connected_iha5.location.global_relative_frame.lon) #drone5 'nin lon(x) ekseninde anlik degeri
        anlik_u_by5 = str(connected_iha5.location.global_relative_frame.lat) #drone5 'nin lat(y) ekseninde anlik degeri

        anlik_u_bx1 = anlik_u_bx1.replace("149.","")
        anlik_u_bx2 = anlik_u_bx2.replace("149.","")
        anlik_u_bx3 = anlik_u_bx3.replace("149.","")
        anlik_u_bx4 = anlik_u_bx4.replace("149.","")
        anlik_u_bx5 = anlik_u_bx5.replace("149.","")

        anlik_u_by1 = anlik_u_by1.replace("-35.","")
        anlik_u_by2 = anlik_u_by2.replace("-35.","")
        anlik_u_by3 = anlik_u_by3.replace("-35.","")
        anlik_u_by4 = anlik_u_by4.replace("-35.","")
        anlik_u_by5 = anlik_u_by5.replace("-35.","")


        if len(anlik_u_bx1) ==7:
            anlik_u_bx1 = anlik_u_bx1[:6]

        if len(anlik_u_bx2) ==7:
            anlik_u_bx2 = anlik_u_bx2[:6]

        if len(anlik_u_bx3) ==7:
            anlik_u_bx3 = anlik_u_bx3[:6]

        if len(anlik_u_bx4) == 7:
            anlik_u_bx4 = anlik_u_bx4[:6]
        
        if len(anlik_u_bx5) ==7:
            anlik_u_bx5 = anlik_u_bx5[:6]
            
        if len(anlik_u_by1) ==7:
            anlik_u_by1 = anlik_u_by1[:6]

        if len(anlik_u_by2) ==7:
            anlik_u_by2 = anlik_u_by2[:6]

        if len(anlik_u_by3) ==7:
            anlik_u_by3 = anlik_u_by3[:6]

        if len(anlik_u_by4) ==7:
            anlik_u_by4 = anlik_u_by4[:6]
        
        if len(anlik_u_by5) ==7:
            anlik_u_by5 = anlik_u_by5[:6]
        pixel = 2
        cord_y = 20
        cord_x = 20 
        cord_z = pixel * 2
        


        drone1_x = connected_iha.location.global_relative_frame.lon
        drone2_x = connected_iha2.location.global_relative_frame.lon
        drone3_x = connected_iha3.location.global_relative_frame.lon
        drone4_x = connected_iha4.location.global_relative_frame.lon
        drone5_x = connected_iha5.location.global_relative_frame.lon

        drone1_y = connected_iha.location.global_relative_frame.lat
        drone2_y = connected_iha2.location.global_relative_frame.lat
        drone3_y = connected_iha3.location.global_relative_frame.lat
        drone4_y = connected_iha4.location.global_relative_frame.lat
        drone5_y = connected_iha5.location.global_relative_frame.lat

        const_alt = connected_iha.location.global_relative_frame.alt
        new_alt = connected_iha.location.global_relative_frame.alt  + cord_z
        
        e_Loc1 = LocationGlobalRelative(drone1_y,drone1_x,new_alt)
        e_Loc2 = LocationGlobalRelative(drone2_y,drone2_x,new_alt)
        e_Loc3 = LocationGlobalRelative(drone3_y,drone3_x,new_alt)
        e_Loc4 = LocationGlobalRelative(drone4_y,drone4_x,new_alt)
        e_Loc5 = LocationGlobalRelative(drone5_y,drone5_x,new_alt)

        connected_iha.simple_goto(e_Loc1)
        connected_iha2.simple_goto(e_Loc2)
        connected_iha3.simple_goto(e_Loc3)
        connected_iha4.simple_goto(e_Loc4)
        connected_iha5.simple_goto(e_Loc5)          #dronlar yukseldi

        cord_x = int(cord_x * 9.05)
        cord_y = int(cord_y * 9.05)

        anlik_u_bx1 = int(anlik_u_bx1) - cord_x 
        anlik_u_bx2 = int(anlik_u_bx2) - cord_x
        anlik_u_bx3 = int(anlik_u_bx3) - cord_x
        anlik_u_bx4 = int(anlik_u_bx4) - cord_x
        anlik_u_bx5 = int(anlik_u_bx5) - cord_x

        anlik_u_by1 = int(anlik_u_by1) - cord_y
        anlik_u_by2 = int(anlik_u_by2) - cord_y
        anlik_u_by3 = int(anlik_u_by3) - cord_y
        anlik_u_by4 = int(anlik_u_by4) - cord_y
        anlik_u_by5 = int(anlik_u_by5) - cord_y

        anlik_u_bx1 = str(anlik_u_bx1)
        anlik_u_bx1 = ("149.") + anlik_u_bx1
        anlik_u_bx1 = float(anlik_u_bx1)

        anlik_u_bx2 = str(anlik_u_bx2)
        anlik_u_bx2 = ("149.") + anlik_u_bx2
        anlik_u_bx2 = float(anlik_u_bx2)

        anlik_u_bx3 = str(anlik_u_bx3)
        anlik_u_bx3 = ("149.") + anlik_u_bx3
        anlik_u_bx3 = float(anlik_u_bx3)

        anlik_u_bx4 = str(anlik_u_bx4)
        anlik_u_bx4 = ("149.") + anlik_u_bx4
        anlik_u_bx4 = float(anlik_u_bx4)

        anlik_u_bx5 = str(anlik_u_bx5)
        anlik_u_bx5 = ("149.") + anlik_u_bx5
        anlik_u_bx5 = float(anlik_u_bx5)
        
        anlik_u_by1 = str(anlik_u_by1)
        anlik_u_by1 = ("-35.") + anlik_u_by1
        anlik_u_by1 = float(anlik_u_by1)

        anlik_u_by2 = str(anlik_u_by2)
        anlik_u_by2 = ("-35.") + anlik_u_by2
        anlik_u_by2 = float(anlik_u_by2)

        anlik_u_by3 = str(anlik_u_by3)
        anlik_u_by3 = ("-35.") + anlik_u_by3
        anlik_u_by3 = float(anlik_u_by3)

        anlik_u_by4 = str(anlik_u_by4)
        anlik_u_by4 = ("-35.") + anlik_u_by4
        anlik_u_by4 = float(anlik_u_by4)

        anlik_u_by5 = str(anlik_u_by5)
        anlik_u_by5 = ("-35.") + anlik_u_by5
        anlik_u_by5 = float(anlik_u_by5)

        e2_loc1 = LocationGlobalRelative(anlik_u_by1,anlik_u_bx1,new_alt)
        e2_loc2 = LocationGlobalRelative(anlik_u_by2,anlik_u_bx2,new_alt)
        e2_loc3 = LocationGlobalRelative(anlik_u_by3,anlik_u_bx3,new_alt)
        e2_loc4 = LocationGlobalRelative(anlik_u_by4,anlik_u_bx4,new_alt)
        e2_loc5 = LocationGlobalRelative(anlik_u_by5,anlik_u_bx5,new_alt)

        connected_iha.goto_simple(e2_loc1)
        connected_iha2.goto_simple(e2_loc2)
        connected_iha3.goto_simple(e2_loc3)
        connected_iha4.goto_simple(e2_loc4)
        connected_iha5.goto_simple(e2_loc5)

        time.sleep(20)                    # yatay ve dikey eksende hareket edip engeli geçti

        e2_loc1 = LocationGlobalRelative(anlik_u_by1,anlik_u_bx1,const_alt)
        e2_loc2 = LocationGlobalRelative(anlik_u_by2,anlik_u_bx2,const_alt)
        e2_loc3 = LocationGlobalRelative(anlik_u_by3,anlik_u_bx3,const_alt)
        e2_loc4 = LocationGlobalRelative(anlik_u_by4,anlik_u_bx4,const_alt)
        e2_loc5 = LocationGlobalRelative(anlik_u_by5,anlik_u_bx5,const_alt)


        connected_iha.goto_simple(e2_loc1)
        connected_iha2.goto_simple(e2_loc2)
        connected_iha3.goto_simple(e2_loc3)
        connected_iha4.goto_simple(e2_loc4)
        connected_iha5.goto_simple(e2_loc5)
                                            #eski yüksekligine geri geldi
        time.sleep(10)

        lon2= str(lon)
        lon2 = lon2.replace("149.","")
        lon2 = int(lon2) - 2

        lon3 = str(lon)
        lon3 = lon3.replace("149.","")
        lon3 = int(lon3) + 2

        lon4 = str(lon)
        lon4 = lon4.replace("149.","")
        lon4 = int(lon4) - 4

        lon5 = str(lon)
        lon5 = lon5.replace("149.","")
        lon5 = int(lon5) + 4


        lon2 = str(lon2)
        lon2 = ("149.") + lon2
        lon2 = float(lon2)

        lon3 = str(lon3)
        lon3 = ("149.") + lon3
        lon3 = float(lon3)

        lon4 = str(lon4)
        lon4 = ("149.") + lon4
        lon4 = float(lon4)

        lon5 = str(lon5)
        lon5 = ("149.") + lon5
        lon5 = float(lon5)

        nnext_newLoc = LocationGlobalRelative(lat,lon, alt)
        nnext_newLoc2 = LocationGlobalRelative(lat,lon2, alt)
        nnext_newLoc3 = LocationGlobalRelative(lat,lon3, alt)
        nnext_newLoc4 = LocationGlobalRelative(lat,lon4, alt)
        nnext_newLoc5 = LocationGlobalRelative(lat,lon5, alt)

        connected_iha.simple_goto(nnext_newLoc)
        connected_iha2.simple_goto(nnext_newLoc2)
        connected_iha3.simple_goto(nnext_newLoc3)
        connected_iha4.simple_goto(nnext_newLoc4)
        connected_iha5.simple_goto(nnext_newLoc5)    # Engeli aştıktan sonra hedefe tekrar devam ediyor

        currentLocation = connected_iha5.location.global_relative_frame
        targetDistance = get_distance_metres(currentLocation, nnext_newLoc5)
        if targetDistance >3:
                while connected_iha5.mode.name == "GUIDED":  
                    remainingDistance = get_distance_metres(connected_iha5.location.global_frame, nnext_newLoc5)
                    print("(SURU) Hedefe Olan Mesafe : ", remainingDistance)
                    if remainingDistance <= targetDistance * 0.1:  
                        print("SURU hedefe ulasti")
                        break;
                    time.sleep(2)
        
        time.sleep(15)




def arama_algoritm(cap_1,cap_2,yukseklik):


    anlik_u_bx1 = str(connected_iha.location.global_relative_frame.lon) #drone1 'nin lon(x) ekseninde anlik degeri
    anlik_u_by1 = str(connected_iha.location.global_relative_frame.lat) #drone1 'nin lat(y) ekseninde anlik degeri

    anlik_u_bx2 = str(connected_iha2.location.global_relative_frame.lon) #drone2 'nin lon(x) ekseninde anlik degeri
    anlik_u_by2 = str(connected_iha2.location.global_relative_frame.lat) #drone2 'nin lat(y) ekseninde anlik degeri

    anlik_u_bx3 = str(connected_iha3.location.global_relative_frame.lon) #drone3 'un lon(x) ekseninde anlik degeri
    anlik_u_by3 = str(connected_iha3.location.global_relative_frame.lat) #drone3 'un lat(y) ekseninde anlik degeri

    anlik_u_bx4 = str(connected_iha4.location.global_relative_frame.lon) #drone4 'nin lon(x) ekseninde anlik degeri
    anlik_u_by4 = str(connected_iha4.location.global_relative_frame.lat)  # drone4 'un lat(y) ekseninde anlik degeri

    anlik_u_bx5 = str(connected_iha5.location.global_relative_frame.lon) #drone5 'nin lon(x) ekseninde anlik degeri
    anlik_u_by5 = str(connected_iha5.location.global_relative_frame.lat) #drone5 'nin lat(y) ekseninde anlik degeri

    anlik_u_bx1 = anlik_u_bx1.replace("149.","")
    anlik_u_bx2 = anlik_u_bx2.replace("149.","")
    anlik_u_bx4 = anlik_u_bx4.replace("149.","")

    anlik_u_by1 = anlik_u_by1.replace("-35.","")
    anlik_u_by2 = anlik_u_by2.replace("-35.","")
    anlik_u_by4 = anlik_u_by4.replace("-35.","")


    print(len(anlik_u_bx1))
    print(len(anlik_u_by1))


    if len(anlik_u_bx1)==5:  
        print("5 hane")
        anlik_u_bx1 = anlik_u_bx1 + ("0")
            
    if len(anlik_u_bx2)==5:  
        print("5 hane")
        anlik_u_bx2 = anlik_u_bx2 + ("0")
            
            
            
    if len(anlik_u_bx4)==5:  
        print("5 hane")
        anlik_u_bx4 = anlik_u_bx4 + ("0")
            
            
    if len(anlik_u_by1)==5:  
        print("5 hane")
        anlik_u_by1 = anlik_u_by1 + ("0")
            
    if len(anlik_u_by2)==5:  
        print("5 hane")
        anlik_u_by2 = anlik_u_by2 + ("0")
        
    if len(anlik_u_by4)==5:  
        print("5 hane")
        anlik_u_by4 = anlik_u_by4 + ("0")

    if len(anlik_u_bx1) ==7:
        anlik_u_bx1 = anlik_u_bx1[:6]

    if len(anlik_u_bx2) ==7:
        anlik_u_bx2 = anlik_u_bx2[:6]

    if len(anlik_u_bx4) == 7:
        anlik_u_bx4 = anlik_u_bx4[:6]

    if len(anlik_u_by1) ==7:
        anlik_u_by1 = anlik_u_by1[:6]

    if len(anlik_u_by2) ==7:
        anlik_u_by2 = anlik_u_by2[:6]

    if len(anlik_u_by4) ==7:
        anlik_u_by4 = anlik_u_by4[:6]

    
    cord_cap_1  = cap_1 * 9.05 # 1.halka icin uzunluk
    cord_cap_2 = cap_2 * 9.05 # 2.halka icin uzunluk


    loc1_x = int(int(anlik_u_bx1) + cord_cap_1) 
    loc1_x = str(loc1_x)
    loc1_x = ("149.") + loc1_x
    loc1_x = float(loc1_x)

    loc1_y = str(anlik_u_by1)
    loc1_y = ("-35.") + loc1_y
    loc1_y = float(loc1_y)
    
    Loc1 = LocationGlobalRelative(loc1_y,loc1_x,yukseklik) #drone1'in sagindaki nokta 
    

    loc2_x = str(anlik_u_bx1)
    loc2_x = ("149.") + loc2_x
    loc2_x = float(loc2_x)

    loc2_y = int(int(anlik_u_by1) - cord_cap_1)
    loc2_y = str(loc2_y)
    loc2_y = ("-35.") + loc2_y
    loc2_y = float(loc2_y)
    
    Loc2 = LocationGlobalRelative(loc2_y,loc2_x,yukseklik) # drone1'in onundeki nokta
   
    loc3_x = int(int(anlik_u_bx1) - cord_cap_1) 
    loc3_x = str(loc3_x)
    loc3_x = ("149.") + loc3_x
    loc3_x = float(loc3_x)

    loc3_y = str(anlik_u_by1)
    loc3_y = ("-35.") + loc3_y
    loc3_y = float(loc3_y)

    Loc3 = LocationGlobalRelative(loc3_y , loc3_x, yukseklik) # drone1'in solundaki nokta

    loc4_x = str(anlik_u_bx1)
    loc4_x = ("149.") + loc4_x
    loc4_x = float(loc4_x)

    loc4_y = int(int(anlik_u_by1) + cord_cap_1)
    loc4_y = str(loc4_y)
    loc4_y = ("-35.") + loc4_y
    loc4_y = float(loc4_y)

    Loc4 = LocationGlobalRelative(loc4_y, loc4_x, yukseklik) # drone1'in asagisindaki nokta
    
    
    
    g_loc1_x = int(int(anlik_u_bx1) - cord_cap_2)     
    g_loc1_x = str(g_loc1_x)
    g_loc1_x = ("149.") + g_loc1_x
    g_loc1_x = float(g_loc1_x)

    g_loc1_y = str(anlik_u_by1)
    g_loc1_y = ("-35.") + g_loc1_y
    g_loc1_y = float(g_loc1_y)

    g_Loc1 = LocationGlobalRelative(g_loc1_y,g_loc1_x,yukseklik)     # Sol-Gozlemci IHA'nin 1. noktasi

    g_loc2_x = int(int(anlik_u_bx1) - cord_cap_2) 
    g_loc2_x = str(g_loc2_x)
    g_loc2_x = ("149.") + g_loc2_x
    g_loc2_x = float(g_loc2_x)

    g_loc2_y = int(anlik_u_by1) - int(int(cord_cap_2)-1200)
    g_loc2_y = str(g_loc2_y)
    g_loc2_y = ("-35.") + g_loc2_y
    g_loc2_y = float(g_loc2_y)

    g_Loc2 = LocationGlobalRelative(g_loc2_y,g_loc2_x,yukseklik)   # Sol-Gozlemci İHA'nin 2. noktasi

    g_loc3_x = int(anlik_u_bx1) #- cord_cap_2) 
    g_loc3_x = str(g_loc3_x)
    g_loc3_x = ("149.") + g_loc3_x
    g_loc3_x = float(g_loc3_x)

    g_loc3_y = int(anlik_u_by1) - int(int(cord_cap_2)-1200)
    g_loc3_y = str(g_loc3_y)
    g_loc3_y = ("-35.") + g_loc3_y
    g_loc3_y = float(g_loc3_y)

    g_Loc3 = LocationGlobalRelative(g_loc3_y,g_loc3_x,yukseklik)   # Sol-Gozlemci İHA'nin 3. noktasi

    g_loc4_x = int(anlik_u_bx1) #- cord_cap_2) 
    g_loc4_x = str(g_loc4_x)
    g_loc4_x = ("149.") + g_loc4_x
    g_loc4_x = float(g_loc4_x)

    g_loc4_y = int(anlik_u_by1) - int(int(cord_cap_2)-900)
    g_loc4_y = str(g_loc4_y)
    g_loc4_y = ("-35.") + g_loc4_y
    g_loc4_y = float(g_loc4_y)

    g_Loc4 = LocationGlobalRelative(g_loc4_y,g_loc4_x,yukseklik)   # Sol-Gozlemci İHA'nin 4. noktasi

    g_loc5_x = int(int(anlik_u_bx1) - cord_cap_2) 
    g_loc5_x = str(g_loc5_x)
    g_loc5_x = ("149.") + g_loc5_x
    g_loc5_x = float(g_loc5_x)

    g_loc5_y = int(anlik_u_by1) - int(int(cord_cap_2)-900)
    g_loc5_y = str(g_loc5_y)
    g_loc5_y = ("-35.") + g_loc5_y
    g_loc5_y = float(g_loc5_y)

    g_Loc5 = LocationGlobalRelative(g_loc5_y,g_loc5_x,yukseklik)   # Sol-Gozlemci İHA'nin 5. noktasi

    g_loc6_x = int(int(anlik_u_bx1) -cord_cap_2) 
    g_loc6_x = str(g_loc6_x)
    g_loc6_x = ("149.") + g_loc6_x
    g_loc6_x = float(g_loc6_x)

    g_loc6_y = int(anlik_u_by1) - int(int(cord_cap_2)-600)
    g_loc6_y = str(g_loc6_y)
    g_loc6_y = ("-35.") + g_loc6_y
    g_loc6_y = float(g_loc6_y)

    g_Loc6 = LocationGlobalRelative(g_loc6_y,g_loc6_x,yukseklik)   # Sol-Gozlemci İHA'nin 6. noktasi

    g_loc7_x = int(anlik_u_bx1)  
    g_loc7_x = str(g_loc7_x)
    g_loc7_x = ("149.") + g_loc7_x
    g_loc7_x = float(g_loc7_x)

    g_loc7_y = int(anlik_u_by1) - int(int(cord_cap_2)-600)
    g_loc7_y = str(g_loc7_y)
    g_loc7_y = ("-35.") + g_loc7_y
    g_loc7_y = float(g_loc7_y)

    g_Loc7 = LocationGlobalRelative(g_loc7_y,g_loc7_x,yukseklik)   # Sol-Gozlemci İHA'nın 7. noktası

    g_loc8_x = int(anlik_u_bx1)
    g_loc8_x = str(g_loc8_x)
    g_loc8_x = ("149.") + g_loc8_x
    g_loc8_x = float(g_loc8_x)

    g_loc8_y = int(anlik_u_by1) - int(int(cord_cap_2)-90)
    g_loc8_y = str(g_loc8_y)
    g_loc8_y = ("-35.") + g_loc8_y
    g_loc8_y = float(g_loc8_y)

    g_Loc8 = LocationGlobalRelative(g_loc8_y,g_loc8_x,yukseklik-35)   # Sol-Gozlemci İHA'nın 8. noktası
    
    g_loc9_x = int(int(anlik_u_bx1) - cord_cap_2)
    g_loc9_x = str(g_loc9_x)
    g_loc9_x = ("149.") + g_loc9_x
    g_loc9_x = float(g_loc9_x)

    g_loc9_y = int(anlik_u_by1) - int(int(cord_cap_2)-90)
    g_loc9_y = str(g_loc9_y)
    g_loc9_y = ("-35.") + g_loc9_y
    g_loc9_y = float(g_loc9_y)

    g_Loc9 = LocationGlobalRelative(g_loc9_y,g_loc9_x,yukseklik-48)   # Sol-Gozlemci İHA'nın 9. noktası

    sag_g_loc1_x = int(int(anlik_u_bx1) - cord_cap_2 + 3000) 
    sag_g_loc1_x = str(sag_g_loc1_x)
    sag_g_loc1_x = ("149.") + sag_g_loc1_x
    sag_g_loc1_x = float(sag_g_loc1_x)

    sag_g_loc1_y = int(anlik_u_by1) #- int(cord_cap_2)
    sag_g_loc1_y = str(sag_g_loc1_y)
    sag_g_loc1_y = ("-35.") + sag_g_loc1_y
    sag_g_loc1_y = float(sag_g_loc1_y)

    sag_g_Loc1 = LocationGlobalRelative(sag_g_loc1_y,sag_g_loc1_x,yukseklik)   # Sag-Gozlemci İHA'nın 1. noktası


    sag_g_loc2_x = int(int(anlik_u_bx1) - cord_cap_2 + 3000) 
    sag_g_loc2_x = str(sag_g_loc2_x)
    sag_g_loc2_x = ("149.") + sag_g_loc2_x
    sag_g_loc2_x = float(sag_g_loc2_x)

    sag_g_loc2_y = int(anlik_u_by1) - int(int(cord_cap_2)-1200)
    sag_g_loc2_y = str(sag_g_loc2_y)
    sag_g_loc2_y = ("-35.") + sag_g_loc2_y
    sag_g_loc2_y = float(sag_g_loc2_y)

    sag_g_Loc2 = LocationGlobalRelative(sag_g_loc2_y,sag_g_loc2_x,yukseklik)   # Sag-Gozlemci İHA'nın 2. noktası

    sag_g_loc3_x = int(int(anlik_u_bx1) - cord_cap_2 + 1600) 
    sag_g_loc3_x = str(sag_g_loc3_x)
    sag_g_loc3_x = ("149.") + sag_g_loc3_x
    sag_g_loc3_x = float(sag_g_loc3_x)

    sag_g_loc3_y = int(anlik_u_by1) - int(int(cord_cap_2)-1200)
    sag_g_loc3_y = str(sag_g_loc3_y)
    sag_g_loc3_y = ("-35.") + sag_g_loc3_y
    sag_g_loc3_y = float(sag_g_loc3_y)

    sag_g_Loc3 = LocationGlobalRelative(sag_g_loc3_y,sag_g_loc3_x,yukseklik)   # Sag-Gozlemci İHA'nın 3. noktası

    sag_g_loc4_x = int(int(anlik_u_bx1) - cord_cap_2 + 1600) 
    sag_g_loc4_x = str(sag_g_loc4_x)
    sag_g_loc4_x = ("149.") + sag_g_loc4_x
    sag_g_loc4_x = float(sag_g_loc4_x)

    sag_g_loc4_y = int(anlik_u_by1) - int(int(cord_cap_2)-900)
    sag_g_loc4_y = str(sag_g_loc4_y)
    sag_g_loc4_y = ("-35.") + sag_g_loc4_y
    sag_g_loc4_y = float(sag_g_loc4_y)

    sag_g_Loc4 = LocationGlobalRelative(sag_g_loc4_y,sag_g_loc4_x,yukseklik)   # Sag-Gozlemci İHA'nın 4. noktası

    sag_g_loc5_x = int(int(anlik_u_bx1) - cord_cap_2 + +3000) 
    sag_g_loc5_x = str(sag_g_loc5_x)
    sag_g_loc5_x = ("149.") + sag_g_loc5_x
    sag_g_loc5_x = float(sag_g_loc5_x)

    sag_g_loc5_y = int(anlik_u_by1) - int(int(cord_cap_2)-900)
    sag_g_loc5_y = str(sag_g_loc5_y)
    sag_g_loc5_y = ("-35.") + sag_g_loc5_y
    sag_g_loc5_y = float(sag_g_loc5_y)

    sag_g_Loc5 = LocationGlobalRelative(sag_g_loc5_y,sag_g_loc5_x,yukseklik)   # Sag-Gozlemci İHA'nın 5. noktası

    sag_g_loc6_x = int(int(anlik_u_bx1) - cord_cap_2 + 3000) 
    sag_g_loc6_x = str(sag_g_loc6_x)
    sag_g_loc6_x = ("149.") + sag_g_loc6_x
    sag_g_loc6_x = float(sag_g_loc6_x)

    sag_g_loc6_y = int(anlik_u_by1) - int(int(cord_cap_2)-600)
    sag_g_loc6_y = str(sag_g_loc6_y)
    sag_g_loc6_y = ("-35.") + sag_g_loc6_y
    sag_g_loc6_y = float(sag_g_loc6_y)

    sag_g_Loc6 = LocationGlobalRelative(sag_g_loc6_y,sag_g_loc6_x,yukseklik)   # Sag-Gozlemci İHA'nın 6. noktası

    sag_g_loc7_x = int(int(anlik_u_bx1) - cord_cap_2 + 1600) 
    sag_g_loc7_x = str(sag_g_loc7_x)
    sag_g_loc7_x = ("149.") + sag_g_loc7_x
    sag_g_loc7_x = float(sag_g_loc7_x)

    sag_g_loc7_y = int(anlik_u_by1) - int(int(cord_cap_2)-600) #- int(cord_cap_2)
    sag_g_loc7_y = str(sag_g_loc7_y)
    sag_g_loc7_y = ("-35.") + sag_g_loc7_y
    sag_g_loc7_y = float(sag_g_loc7_y)

    sag_g_Loc7 = LocationGlobalRelative(sag_g_loc7_y,sag_g_loc7_x,yukseklik)   # Sag-Gozlemci İHA'nın 7. noktasi

    sag_g_loc8_x = int(int(anlik_u_bx1) - cord_cap_2 + 1600) 
    sag_g_loc8_x = str(sag_g_loc8_x)
    sag_g_loc8_x = ("149.") + sag_g_loc8_x
    sag_g_loc8_x = float(sag_g_loc8_x)

    sag_g_loc8_y = int(anlik_u_by1) - int(int(cord_cap_2)-90) #- int(cord_cap_2)
    sag_g_loc8_y = str(sag_g_loc8_y)
    sag_g_loc8_y = ("-35.") + sag_g_loc8_y
    sag_g_loc8_y = float(sag_g_loc8_y)

    sag_g_Loc8 = LocationGlobalRelative(sag_g_loc8_y,sag_g_loc8_x,yukseklik)   # Sag-Gozlemci İHA'nın 8. noktasi

    sag_g_loc9_x = int(int(anlik_u_bx1) - cord_cap_2 + 3000) 
    sag_g_loc9_x = str(sag_g_loc9_x)
    sag_g_loc9_x = ("149.") + sag_g_loc9_x
    sag_g_loc9_x = float(sag_g_loc9_x)

    sag_g_loc9_y = int(anlik_u_by1) - int(int(cord_cap_2)-90) #- int(cord_cap_2)
    sag_g_loc9_y = str(sag_g_loc9_y)
    sag_g_loc9_y = ("-35.") + sag_g_loc9_y
    sag_g_loc9_y = float(sag_g_loc9_y)

    sag_g_Loc9 = LocationGlobalRelative(sag_g_loc9_y,sag_g_loc9_x,yukseklik)   # Sag-Gozlemci İHA'nın 9. noktasi

    sayac = 0
    while sayac != 9:
        
        if sayac == 0 or sayac ==4 or sayac ==8 or sayac==12:
            if sayac == 4:
                connected_iha3.simple_goto(Loc2)
                connected_iha2.simple_goto(Loc4)
                connected_iha4.simple_goto(g_Loc5)
                connected_iha5.simple_goto(sag_g_Loc6)
                sayac = sayac +1
                print("{}.konumlari".format(sayac))
                kkontrol_iha4(g_Loc5)
                time.sleep(5)
            else:
                connected_iha3.simple_goto(Loc2)
                connected_iha2.simple_goto(Loc4)
                connected_iha4.simple_goto(g_Loc1)
                connected_iha5.simple_goto(sag_g_Loc1)
                sayac = sayac +1
                print("{}.konumlari".format(sayac))
                kkontrol_iha4(g_Loc1)
                time.sleep(5)


        elif sayac==1 or sayac == 5 or sayac ==9:
            if sayac == 5:
                connected_iha3.simple_goto(Loc3)
                connected_iha2.simple_goto(Loc1)
                connected_iha4.simple_goto(g_Loc6)
                connected_iha5.simple_goto(sag_g_Loc6)
                sayac = sayac +1
                print("{}.konumlari".format(sayac))
                kkontrol_iha4(g_Loc6)
                time.sleep(5)
            else:
                connected_iha3.simple_goto(Loc3)
                connected_iha2.simple_goto(Loc1)
                connected_iha4.simple_goto(g_Loc2)
                connected_iha5.simple_goto(sag_g_Loc2)
                sayac = sayac +1
                print("{}.konumlari".format(sayac))
                if nesne.sinyal ==1:
                    savasciGit()
                kkontrol_iha4(g_Loc2)
                time.sleep(5)

        elif sayac==2 or sayac== 6 or sayac ==10:
            if sayac == 6:
                connected_iha3.simple_goto(Loc4)
                connected_iha2.simple_goto(Loc2)
                connected_iha4.simple_goto(g_Loc7)
                connected_iha5.simple_goto(sag_g_Loc7)
                sayac = sayac +1
                print("{}.konumlari".format(sayac))
                kkontrol_iha4(g_Loc7)
                time.sleep(5)
            else:

                connected_iha3.simple_goto(Loc4)
                connected_iha2.simple_goto(Loc2)
                connected_iha4.simple_goto(g_Loc3)
                connected_iha5.simple_goto(sag_g_Loc3)
                sayac = sayac +1
                print("{}.konumlari".format(sayac))
                kkontrol_iha4(g_Loc3)
                time.sleep(5)

        elif sayac==3 or sayac == 7 or sayac==11:
            if sayac ==7:
                connected_iha3.simple_goto(Loc1)
                connected_iha2.simple_goto(Loc3)
                connected_iha4.simple_goto(g_Loc8)
                connected_iha5.simple_goto(sag_g_Loc8)
                sayac = sayac +1
                print("{}.konumlari".format(sayac))
                kkontrol_iha4(g_Loc8)
                time.sleep(5)
            else:

                connected_iha3.simple_goto(Loc1)
                connected_iha2.simple_goto(Loc3)
                connected_iha4.simple_goto(g_Loc4)
                connected_iha5.simple_goto(sag_g_Loc4)
                sayac = sayac +1
                print("{}.konumlari".format(sayac))
                kkontrol_iha4(g_Loc4)
                time.sleep(5)
        if sayac == 8:
            connected_iha3.simple_goto(Loc2)
            connected_iha2.simple_goto(Loc4)
            connected_iha4.simple_goto(g_Loc9)
            connected_iha5.simple_goto(sag_g_Loc9)
            sayac = sayac +1
            print("{}.konumlari".format(sayac))
            if nesne.sinyal==1:
                print("sinyal girdi")
                savasciGit()
            kkontrol_iha4(g_Loc9)
            time.sleep(5)
    print("Arama Algoritmasi tamamlandi...")

def kontrol_iha2(newLoc):
    currentLocation = connected_iha2.location.global_relative_frame
    targetDistance = get_distance_metres(currentLocation, newLoc)
    if targetDistance >2:
        while connected_iha2.mode.name == "GUIDED":  
            remainingDistance = get_distance_metres(connected_iha2.location.global_frame, newLoc)
            print("iha2 Hedefe Olan Mesafe : ", remainingDistance)
            if remainingDistance <= targetDistance * 0.9:  
                print("iha2 hedefe ulasti")
                break;
            time.sleep(2)

def savasciGit():
    gidilecek_loc_x = connected_iha4.location.global_relative_frame.lon
    gidilecek_loc_y =  connected_iha4.location.global_relative_frame.lat
    gidilecek_loc_z =  connected_iha4.location.global_relative_frame.alt
    go_loc = LocationGlobalRelative(gidilecek_loc_y,gidilecek_loc_x,gidilecek_loc_z)
    connected_iha2.simple_goto(go_loc)
    print("gozlemci gordu , savasci(iha2) gidiyor...")

def kontrol_iha3(newLoc):
    currentLocation = connected_iha3.location.global_relative_frame
    targetDistance = get_distance_metres(currentLocation, newLoc)
    while connected_iha3.mode.name == "GUIDED": 
        remainingDistance = get_distance_metres(connected_iha3.location.global_frame, newLoc)
        print("iha3 Hedefe Olan Mesafe : ", remainingDistance)
        if remainingDistance <= targetDistance * 0.9:  
            print("iha3 hedefe ulasti")
            break;
        time.sleep(2)

def kontrol_iha4(newLoc):
    currentLocation = connected_iha4.location.global_relative_frame
    targetDistance = get_distance_metres(currentLocation, newLoc)
    if targetDistance > 2:
        while connected_iha4.mode.name == "GUIDED": 
            remainingDistance = get_distance_metres(connected_iha4.location.global_frame, newLoc)
            print("iha4 Hedefe Olan Mesafe : ", remainingDistance)
            if remainingDistance <= targetDistance * 0.9: 
                print("iha4 hedefe ulasti")
                break;
            time.sleep(2)
def kkontrol_iha4(newLoc):
    currentLocation = connected_iha4.location.global_relative_frame
    targetDistance = get_distance_metres(currentLocation, newLoc)
    if targetDistance > 2:
        while connected_iha4.mode.name == "GUIDED": 
            remainingDistance = get_distance_metres(connected_iha4.location.global_frame, newLoc)
            print("iha4 Hedefe Olan Mesafe : ", remainingDistance)
            if remainingDistance <= targetDistance * 0.1: 
                print("iha4 hedefe ulasti")
                break;
            time.sleep(2)

def kontrol_iha5(newLoc):
    currentLocation = connected_iha5.location.global_relative_frame
    targetDistance = get_distance_metres(currentLocation, newLoc)
    while connected_iha5.mode.name == "GUIDED":  
        remainingDistance = get_distance_metres(connected_iha5.location.global_frame, newLoc)
        print("iha5 Hedefe Olan Mesafe : ", remainingDistance)
        if remainingDistance <= targetDistance * 0.9:  
            print("iha5 hedefe ulasti")
            break;
        time.sleep(2)

def cord_guncelle_bx1_bx2():
    anlik_u_bx = str(connected_iha.location.global_relative_frame.lon) #drone2 'nin lon(x) ekseninde anlik degeri
    anlik_u_bx2 = str(connected_iha2.location.global_relative_frame.lon) #drone4 'un lon(x) ekseninde anlik degeri
    anlik_u_bx = anlik_u_bx.replace("149.","")
    anlik_u_bx2 = anlik_u_bx2.replace("149.","")
    if len(anlik_u_bx) ==7:
        anlik_u_bx = anlik_u_bx[:6]

    if len(anlik_u_bx2) == 7:
        anlik_u_bx2 = anlik_u_bx2[:6]

    ubx1_ubx2_lon = abs(int(anlik_u_bx) - int(anlik_u_bx2)) # drone2.lon ile drone4.lon farki
    ubx1_ubx2_lon = ubx1_ubx2_lon / 9.05
    ubx1_ubx2_lon = round(ubx1_ubx2_lon,1)          #aradaki fark Derece cinsinden metreye donusturuldu

def cord_guncelle_bx2_bx4():
    anlik_u_bx2 = str(connected_iha2.location.global_relative_frame.lon) #drone2 'nin lon(x) ekseninde anlik degeri
    anlik_u_bx4 = str(connected_iha4.location.global_relative_frame.lon) #drone4 'un lon(x) ekseninde anlik degeri
    anlik_u_bx2 = anlik_u_bx2.replace("149.","")
    anlik_u_bx4 = anlik_u_bx4.replace("149.","")
    if len(anlik_u_bx2) ==7:
        anlik_u_bx2 = anlik_u_bx2[:6]

    if len(anlik_u_bx4) == 7:
        anlik_u_bx4 = anlik_u_bx4[:6]
    ubx2_ubx4_lon = abs(int(anlik_u_bx2) - int(anlik_u_bx4)) # drone2.lon ile drone4.lon farki
    ubx2_ubx4_lon = ubx2_ubx4_lon / 9.05
    ubx2_ubx4_lon = round(ubx2_ubx4_lon,1)          #aradaki fark Derece cinsinden metreye donusturuldu

def cord_guncelle_by1_by2():
    anlik_u_by = str(connected_iha.location.global_relative_frame.lat) #drone2 'nin lat(y) ekseninde anlik degeri
    anlik_u_by2 = str(connected_iha2.location.global_relative_frame.lat) #drone4 'un lat(y) ekseninde anlik degeri
    anlik_u_by = anlik_u_by.replace("-35.","")
    anlik_u_by2 = anlik_u_by2.replace("-35.","")
    if len(anlik_u_by) ==7:
        anlik_u_by = anlik_u_by[:6]

    if len(anlik_u_by2) ==7:
        anlik_u_by2 = anlik_u_by2[:6]

    uby1_uby2_lat = abs(int(anlik_u_by) - int(anlik_u_by2)) # drone2.lat ile drone4.lat farki
    uby1_uby2_lat = uby1_uby2_lat / 9.05
    uby1_uby2_lat = round(uby1_uby2_lat,1)          #aradaki fark Derece cinsinden metreye donusturuldu

    


def cord_guncelle_by2_by4():
    anlik_u_by2 = str(connected_iha2.location.global_relative_frame.lat) #drone2 'nin lat(y) ekseninde anlik degeri
    anlik_u_by4 = str(connected_iha4.location.global_relative_frame.lat) #drone4 'un lat(y) ekseninde anlik degeri
    anlik_u_by2 = anlik_u_by2.replace("-35.","")
    anlik_u_by4 = anlik_u_by4.replace("-35.","")
    if len(anlik_u_by2) ==7:
        anlik_u_by2 = anlik_u_by2[:6]

    if len(anlik_u_by4) ==7:
        anlik_u_by4 = anlik_u_by4[:6]

    uby2_uby4_lat = abs(int(anlik_u_by2) - int(anlik_u_by4)) # drone2.lat ile drone4.lat farki
    uby2_uby4_lat = uby2_uby4_lat / 9.05
    uby2_uby4_lat = round(uby2_uby4_lat,1)          #aradaki fark Derece cinsinden metreye donusturuldu
    


def formasyon(u_b,yukseklik):
    #const_drone2 = LocationGlobalRelative(-35.3632607,149.165235,3)
    for i in range(7):

            #ub1 = u_b
            ub1 = get_distance_metres(connected_iha.location.global_relative_frame, connected_iha2.location.global_relative_frame)  # drone 1 ile 2 arasi mesafe
            ub1 = int(ub1)
            print("iha 1 ile 2 arasi mesafe(genel) : %s "% ub1)
            u_bx = u_b / math.sqrt(2)  # Gereken uzakligin x ekseni uzunluguu (dron1 ile drone2)
            u_bx = round(u_bx,1)
            u_by = u_b / math.sqrt(2) # Gereken uzakligin y ekseni uzunlugu
            u_by = round(u_by,1)

            ub2 = get_distance_metres(connected_iha2.location.global_relative_frame, connected_iha4.location.global_relative_frame)  # drone 2 ile 4 arasi mesafe
            ub2 = int(ub2)
            print("iha 2 ile 4 arasi mesafe(genel) : %s "% ub2)
            u_bx2 = u_b / math.sqrt(2)  #Gereken uzakligin x ekseni uzunlugu (drone2 ile drone4)
            u_bx2 = round(u_bx2,1)
            u_by2 = u_b / math.sqrt(2)  # Gereken uzakligin y ekseni uzunlugu(drone2 ile drone4)
            u_by2 = round(u_by2, 1)


            anlik_u_bx1 = str(connected_iha.location.global_relative_frame.lon) #drone1 'nin lon(x) ekseninde anlik degeri
            anlik_u_by1 = str(connected_iha.location.global_relative_frame.lat) #drone1 'nin lat(y) ekseninde anlik degeri

            anlik_u_bx2 = str(connected_iha2.location.global_relative_frame.lon) #drone2 'nin lon(x) ekseninde anlik degeri
            anlik_u_by2 = str(connected_iha2.location.global_relative_frame.lat) #drone2 'nin lat(y) ekseninde anlik degeri

            anlik_u_bx4 = str(connected_iha4.location.global_relative_frame.lon) #drone4 'nin lon(x) ekseninde anlik degeri
            anlik_u_by4 = str(connected_iha4.location.global_relative_frame.lat)  # drone4 'un lat(y) ekseninde anlik degeri

            anlik_u_bx1 = anlik_u_bx1.replace("149.","")
            anlik_u_bx2 = anlik_u_bx2.replace("149.","")
            anlik_u_bx4 = anlik_u_bx4.replace("149.","")

            anlik_u_by1 = anlik_u_by1.replace("-35.","")
            anlik_u_by2 = anlik_u_by2.replace("-35.","")
            anlik_u_by4 = anlik_u_by4.replace("-35.","")


            print(len(anlik_u_bx1))
            print(len(anlik_u_by1))


            if len(anlik_u_bx1)==5:  
                print("5 hane")
                anlik_u_bx1 = anlik_u_bx1 + ("0")
            
            if len(anlik_u_bx2)==5:  
                print("5 hane")
                anlik_u_bx2 = anlik_u_bx2 + ("0")
            
            
            
            if len(anlik_u_bx4)==5:  
                print("5 hane")
                anlik_u_bx4 = anlik_u_bx4 + ("0")
            
            
            if len(anlik_u_by1)==5:  
                print("5 hane")
                anlik_u_by1 = anlik_u_by1 + ("0")
            
            if len(anlik_u_by2)==5:  
                print("5 hane")
                anlik_u_by2 = anlik_u_by2 + ("0")

            
            if len(anlik_u_by4)==5:  
                print("5 hane")
                anlik_u_by4 = anlik_u_by4 + ("0")

            if len(anlik_u_bx1) ==7:
                anlik_u_bx1 = anlik_u_bx1[:6]

            if len(anlik_u_bx2) ==7:
                anlik_u_bx2 = anlik_u_bx2[:6]

            if len(anlik_u_bx4) == 7:
                anlik_u_bx4 = anlik_u_bx4[:6]

            if len(anlik_u_by1) ==7:
                anlik_u_by1 = anlik_u_by1[:6]

            if len(anlik_u_by2) ==7:
                anlik_u_by2 = anlik_u_by2[:6]

            if len(anlik_u_by4) ==7:
                anlik_u_by4 = anlik_u_by4[:6]


            print("iha1_lon: %s" % anlik_u_bx1)
            print("iha2_lon: %s" % anlik_u_bx2)
            print("iha4_lon: %s" % anlik_u_bx4)

            print("iha1_lat: %s" % anlik_u_by1)
            print("iha2_lat: %s" % anlik_u_by2)
            print("iha4_lat: %s" % anlik_u_by4)

            ubx1_ubx2_lon = abs(int(anlik_u_bx1) - int(anlik_u_bx2)) # drone1.lon ile drone2.lon farki
            ubx2_ubx4_lon = abs(int(anlik_u_bx2) - int(anlik_u_bx4)) # drone2.lon ile drone4.lon farki

            uby1_uby2_lat = abs(int(anlik_u_by1) - int(anlik_u_by2)) # drone1.lat ile drone2.lat farki
            uby2_uby4_lat = abs(int(anlik_u_by2) - int(anlik_u_by4)) # drone2.lat ile drone4.lat farki


            print("(derece)drone1.lon - drone2.lon :" ,ubx1_ubx2_lon)
            print("(derece)drone2.lon - drone4.lon :" ,ubx2_ubx4_lon)

            ubx1_ubx2_lon = ubx1_ubx2_lon / 9.05
            ubx1_ubx2_lon = round(ubx1_ubx2_lon,1)          #aradaki fark Derece cinsinden metreye donusturuldu

            ubx2_ubx4_lon = ubx2_ubx4_lon / 9.05
            ubx2_ubx4_lon = round(ubx2_ubx4_lon,1)          #aradaki fark Derece cinsinden metreye donusturuldu

            print("(derece)drone1.lat - drone2.lat :", uby1_uby2_lat)
            print("(derece)drone2.lat - drone4.lat :", uby2_uby4_lat)

            uby1_uby2_lat = uby1_uby2_lat / 9.05            #aradaki fark Derece cinsinden metreye donusturuldu
            uby1_uby2_lat = round(uby1_uby2_lat, 1)

            uby2_uby4_lat = uby2_uby4_lat / 9.05
            uby2_uby4_lat = round(uby2_uby4_lat,1)          #aradaki fark Derece cinsinden metreye donusturuldu




            cord_guncelle_bx1_bx2()
            if ubx1_ubx2_lon < u_bx and anlik_u_bx1 > anlik_u_bx2:                        #drone2, drone1 'in x eksenine gore solunda ve x ekseninde belirlenen uzakliktan daha az ise;
                print("1.if x eksenindeki anlik uzaklik :",ubx1_ubx2_lon)
                eklenecek = u_bx - ubx1_ubx2_lon
                eklenecek = round(eklenecek, 1)
                eklenecek = eklenecek*9.05
                eklenecek = int(eklenecek)
                print("dereceden cikarilmasi  gereken: ",eklenecek)
                eklenecekLoc= int(anlik_u_bx2) - eklenecek
                eklenecekLoc = str(eklenecekLoc)
                eklenecekLoc = ("149.") + eklenecekLoc
                eklenecekLoc = float(eklenecekLoc)
                
                const_drone2 = connected_iha2.location.global_relative_frame
                newLoc = LocationGlobalRelative(const_drone2.lat,eklenecekLoc,yukseklik+1)
                
                if(eklenecek >9):
                    
                    connected_iha2.simple_goto(newLoc)
                    print("(iha2)-- sola dogru gidiyorum...")
                    kontrol_iha2(newLoc= newLoc)
                    time.sleep(8)
                    
                
                
                print("yeni loc v2 :",eklenecekLoc)
                

                print("1.if (x) eklenecek :", eklenecek)
                print("----------------------------------------------")
                #goto_iha2(0,-eklenecek)
            
            cord_guncelle_bx1_bx2()
            if ubx1_ubx2_lon < u_bx and anlik_u_bx1 < anlik_u_bx2:                       #drone2, drone1 'in x eksenine gore saginda ve x ekseninde belirlenen uzakliktan daha az ise;
                print("1.if x eksenindeki anlik uzaklik :", ubx1_ubx2_lon)
                
                conv = ubx1_ubx2_lon * 9.05
                conv = int(conv)
                #eklenecek = u_bx - ubx1_ubx2_lon
            
            
                #eklenecek = eklenecek * 2
                eklenecek = u_bx * 9.05
                eklenecek = int(eklenecek)
                eklenecek = eklenecek + conv
                print("dereceden cikarilmasi  gereken: ", eklenecek)
                eklenecekLoc = int(anlik_u_bx2) - eklenecek
                eklenecekLoc = str(eklenecekLoc)
                eklenecekLoc = ("149.") + eklenecekLoc
                eklenecekLoc = float(eklenecekLoc)

                const_drone2 = connected_iha2.location.global_relative_frame
                newLoc = LocationGlobalRelative(const_drone2.lat, eklenecekLoc, yukseklik+1)

                if (eklenecek > 9):
                    connected_iha2.simple_goto(newLoc)
                    print("(iha2)-- sola dogru gidiyorum...")
                    kontrol_iha2(newLoc=newLoc)
                    time.sleep(8)

                print("----------------------------------------------")
            cord_guncelle_bx1_bx2()
            if ubx1_ubx2_lon > u_bx and anlik_u_bx1 < anlik_u_bx2:                        #drone2, drone1 'in x eksenine gore saginda ve x ekseninde belirlenen uzakliktan daha fazla ise;
                print("1.if x eksenindeki anlik uzaklik (m) :", ubx1_ubx2_lon)
                #eklenecek = ubx1_ubx2_lon - u_bx 
                #eklenecek = round(eklenecek, 1)
                #eklenecek = eklenecek * 2

                conv = ubx1_ubx2_lon * 9.05
                conv = int(conv)
                eklenecek = u_bx * 9.05
                eklenecek = int(eklenecek)
                eklenecek = eklenecek + conv
                print("dereceden cikarilmasi  gereken: ", eklenecek)
                eklenecekLoc = int(anlik_u_bx2) - eklenecek
                eklenecekLoc = str(eklenecekLoc)
                eklenecekLoc = ("149.") + eklenecekLoc
                eklenecekLoc = float(eklenecekLoc)

                const_drone2 = connected_iha2.location.global_relative_frame
                newLoc = LocationGlobalRelative(const_drone2.lat, eklenecekLoc, yukseklik+1)

                if (eklenecek > 9):
                    connected_iha2.simple_goto(newLoc)
                    print("(iha2)-- sola dogru gidiyorum...")
                    kontrol_iha2(newLoc=newLoc)
                    time.sleep(8)

                print("----------------------------------------------")



            else:
                print("1.if(x) esit")

            cord_guncelle_bx1_bx2()    
            if ubx1_ubx2_lon > u_bx and anlik_u_bx1 > anlik_u_bx2:                         #drone2, drone1 'in x eksenine gore solunda ve x ekseninde belirlenen uzakliktan daha fazla ise;
                print("2.if x eksenindeki anlik uzaklik :", ubx1_ubx2_lon)
                eklenecek = ubx1_ubx2_lon - u_bx
                eklenecek = round(eklenecek, 1)
                eklenecek = eklenecek*9.05
                eklenecek = int(eklenecek)
                print("dereceye eklenilmesi  gereken: ",eklenecek)
                eklenecekLoc = int(anlik_u_bx2) + eklenecek
                eklenecekLoc = str(eklenecekLoc)
                eklenecekLoc = ("149.") + eklenecekLoc
                eklenecekLoc = float(eklenecekLoc)
            
                const_drone2 = connected_iha2.location.global_relative_frame
                newLoc = LocationGlobalRelative(const_drone2.lat,eklenecekLoc,yukseklik+1)
                if(eklenecek >15):
                    connected_iha2.simple_goto(newLoc)
                    print("(iha2)-- saga dogru gidiyorum...")

                    kontrol_iha2(newLoc= newLoc)
                    time.sleep(8)
                
                

            
                #goto_iha2(0,eklenecek)
            else:
                print("2.if(x) esit")
                print("---------------------------------------------")
            
            cord_guncelle_by1_by2()
            if uby1_uby2_lat < u_by and anlik_u_by1 <= anlik_u_by2 :                    # y ekseninde drone2, drone1 ' in gerisinde ise;
                print("1.if y eksenindeki anlik uzaklik : ",uby1_uby2_lat)
                eklenecek = u_by - uby1_uby2_lat
                eklenecek = round(eklenecek,1)
                eklenecek = eklenecek*9.05
                eklenecek = int(eklenecek)
                print("derece ile toplanilmasi  gereken(c): ",eklenecek)
                eklenecekLoc = int(anlik_u_by2) + (eklenecek)
                eklenecekLoc = str(eklenecekLoc)
                eklenecekLoc = ("-35.") + eklenecekLoc
                eklenecekLoc = float(eklenecekLoc)
                print("son:",eklenecekLoc)
                
                const_drone2 = connected_iha2.location.global_relative_frame
                newLoc = LocationGlobalRelative(eklenecekLoc,const_drone2.lon,yukseklik+1)
                if(abs(eklenecek) >9):
                    connected_iha2.simple_goto(newLoc)
                    print("(iha2)-- geri dogru gidiyorum...")

                    kontrol_iha2(newLoc= newLoc)
                    time.sleep(8)
            
            cord_guncelle_by1_by2()
            if uby1_uby2_lat < u_by and anlik_u_by1 > anlik_u_by2:                   #drone2 , drone1 'in onunde ise ve istenilen uzakliktan az ise;
                print("1.if y eksenindeki anlik uzaklik : ", uby1_uby2_lat)
                eklenecek = u_by - uby1_uby2_lat
                eklenecek = round(eklenecek, 1)
                eklenecek = eklenecek * 9.05
                eklenecek = int(eklenecek)
                conv_v2 = u_by *9.05
                conv_v2 = int(conv_v2)

                conv = uby1_uby2_lat * 9.05
                conv = int(conv)
                eklenecek = conv_v2 + conv
                print("derece ile toplanilmasi  gereken:(l) ", eklenecek)
                eklenecekLoc = int(anlik_u_by2) - (-eklenecek)
                eklenecekLoc = str(eklenecekLoc)
                eklenecekLoc = ("-35.") + eklenecekLoc
                eklenecekLoc = float(eklenecekLoc)
                print("son:", eklenecekLoc)

                const_drone2 = connected_iha2.location.global_relative_frame
                newLoc = LocationGlobalRelative(eklenecekLoc, const_drone2.lon, yukseklik+1)
                if (abs(eklenecek) > 9):
                    connected_iha2.simple_goto(newLoc)
                    print("(iha2)-- geri dogru gidiyorum...")

                    kontrol_iha2(newLoc=newLoc)
                    time.sleep(8)
                
                
                


                print("----------------------------------------------")
                #goto_iha2(-eklenecek,0)
            else:
                print("1.if (y) esit")

            cord_guncelle_by1_by2()
            if uby1_uby2_lat > u_by and anlik_u_by1 <= anlik_u_by2:               # y ekseninde drone2, drone1 ' in gerisinde ise;
                print("2.if y eksenindeki anlik uzaklik : ",uby1_uby2_lat)
                eklenecek = u_by - uby1_uby2_lat
                eklenecek = round(eklenecek,1)
                eklenecek = eklenecek*9.05
                eklenecek = int(eklenecek)
                print("dereceden cikarilmasi  gereken:(p) ",eklenecek)
                eklenecekLoc = int(anlik_u_by2) - (-eklenecek)
                eklenecekLoc = str(eklenecekLoc)
                eklenecekLoc = ("-35.") + eklenecekLoc
                eklenecekLoc = float(eklenecekLoc)
                print("son:",eklenecekLoc)

                const_drone2 = connected_iha2.location.global_relative_frame
                newLoc = LocationGlobalRelative(eklenecekLoc,const_drone2.lon,yukseklik+1)
                if(abs(eklenecek) >9): 
                    connected_iha2.simple_goto(newLoc)
                    print("(iha2)-- ileri dogru gidiyorum...")

                    kontrol_iha2(newLoc= newLoc)
                    time.sleep(8)

            cord_guncelle_by1_by2()
            if uby1_uby2_lat > u_by and anlik_u_by1 > anlik_u_by2:
                print("2.if y eksenindeki anlik uzaklik : ", uby1_uby2_lat)
                eklenecek =  uby1_uby2_lat - u_by 
                conv = uby1_uby2_lat * 9.05
                conv = int(conv)
                conv_v2 = u_by *9.05
                conv_v2 = int(conv_v2)
                eklenecek = round(eklenecek, 1)
                eklenecek = eklenecek * 9.05
                eklenecek = int(eklenecek)
                eklenecek = conv + conv_v2
                print("dereceden cikarilmasi  gereken: (S) ", eklenecek)
                eklenecekLoc = int(anlik_u_by2) + (eklenecek)
                eklenecekLoc = str(eklenecekLoc)
                eklenecekLoc = ("-35.") + eklenecekLoc
                eklenecekLoc = float(eklenecekLoc)
                print("son:", eklenecekLoc)

                const_drone2 = connected_iha2.location.global_relative_frame
                newLoc = LocationGlobalRelative(eklenecekLoc, const_drone2.lon, yukseklik+1)
                if (abs(eklenecek) > 9):
                    connected_iha2.simple_goto(newLoc)
                    print("(iha2)-- geri dogru gidiyorum...")

                    kontrol_iha2(newLoc=newLoc)
                    time.sleep(8)

                
                


                print("----------------------------------------------")
                #goto_iha2(-eklenecek,0)
            else:
                print("2.if (y) esit")



            print("***************************************************************************************")





            cord_guncelle_bx2_bx4()
            if ubx2_ubx4_lon < u_bx and anlik_u_bx2 > anlik_u_bx4:                        #drone4, drone2 'in x eksenine gore solunda ve x ekseninde belirlenen uzakliktan daha az ise;
                print("(iha4) 1.if x eksenindeki anlik uzaklik :",ubx2_ubx4_lon)
                eklenecek = u_bx - ubx2_ubx4_lon
                eklenecek = round(eklenecek, 1)
                eklenecek = eklenecek*9.05
                eklenecek = int(eklenecek)
                print("(iha4) dereceden cikarilmasi  gereken:(w) ",eklenecek)
                eklenecekLoc= int(anlik_u_bx4) - eklenecek
                eklenecekLoc = str(eklenecekLoc)
                eklenecekLoc = ("149.") + eklenecekLoc
                eklenecekLoc = float(eklenecekLoc)
                
                const_drone4 = connected_iha4.location.global_relative_frame
                newLoc = LocationGlobalRelative(const_drone4.lat,eklenecekLoc,yukseklik-1)
                
                if(eklenecek >12):
                    
                    connected_iha4.simple_goto(newLoc)
                    print("(iha4)-- sola dogru gidiyorum...")
                    kontrol_iha4(newLoc= newLoc)
                    time.sleep(8)
                    
                
                
                print("yeni loc v2 :",eklenecekLoc)
                

                print("----------------------------------------------")
                #goto_iha2(0,-eklenecek)

            
            cord_guncelle_bx2_bx4()
            if ubx2_ubx4_lon < u_bx and anlik_u_bx2 < anlik_u_bx4:                       #drone4, drone2 'nin x eksenine gore saginda ve x ekseninde belirlenen uzakliktan daha az ise;
                print("(iha4) 1.if x eksenindeki anlik uzaklik :", ubx2_ubx4_lon)
                
                conv = ubx2_ubx4_lon * 9.05
                conv = int(conv)
                #eklenecek = u_bx - ubx1_ubx2_lon
            
            
                #eklenecek = eklenecek * 2
                eklenecek = u_bx * 9.05
                eklenecek = int(eklenecek)
                eklenecek = eklenecek + conv
                print("(iha4) dereceden cikarilmasi  gereken:(a) ", eklenecek)
                eklenecekLoc = int(anlik_u_bx4) - eklenecek
                eklenecekLoc = str(eklenecekLoc)
                eklenecekLoc = ("149.") + eklenecekLoc
                eklenecekLoc = float(eklenecekLoc)

                const_drone4 = connected_iha4.location.global_relative_frame
                newLoc = LocationGlobalRelative(const_drone4.lat, eklenecekLoc, yukseklik-1)

                if (eklenecek > 12):
                    connected_iha4.simple_goto(newLoc)
                    print("(iha4)-- sola dogru gidiyorum...")
                    kontrol_iha4(newLoc=newLoc)
                    time.sleep(8)

                print("----------------------------------------------")

            
            cord_guncelle_bx2_bx4()
            if ubx2_ubx4_lon > u_bx and anlik_u_bx2 < anlik_u_bx4:                        #drone4, drone2 'nin x eksenine gore saginda ve x ekseninde belirlenen uzakliktan daha fazla ise;
                
                print("(iha4) 1.if x eksenindeki anlik uzaklik  :", ubx2_ubx4_lon)
                #eklenecek = ubx1_ubx2_lon - u_bx 
                #eklenecek = round(eklenecek, 1)
                #eklenecek = eklenecek * 2

                conv = ubx2_ubx4_lon * 9.05
                conv = int(conv)
                eklenecek = u_bx * 9.05
                eklenecek = int(eklenecek)
                eklenecek = eklenecek + conv
                print("(iha4) dereceden cikarilmasi  gereken:(d) ", eklenecek)
                eklenecekLoc = int(anlik_u_bx4) - eklenecek
                eklenecekLoc = str(eklenecekLoc)
                eklenecekLoc = ("149.") + eklenecekLoc
                eklenecekLoc = float(eklenecekLoc)

                const_drone4 = connected_iha4.location.global_relative_frame
                newLoc = LocationGlobalRelative(const_drone4.lat, eklenecekLoc, yukseklik-1)

                if (eklenecek > 9):
                    connected_iha4.simple_goto(newLoc)
                    print("(iha4)-- sola dogru gidiyorum...")
                    kontrol_iha4(newLoc=newLoc)
                    time.sleep(8)

                print("----------------------------------------------")


            
            else:
                print("(iha4) 1.if(x) esit")

            cord_guncelle_bx2_bx4()
            if ubx2_ubx4_lon > u_bx and anlik_u_bx2 > anlik_u_bx4:                         #drone4, drone2 'nin x eksenine gore solunda ve x ekseninde belirlenen uzakliktan daha fazla ise;
                print("2.if x eksenindeki anlik uzaklik :", ubx2_ubx4_lon)
                eklenecek = ubx2_ubx4_lon - u_bx
                eklenecek = round(eklenecek, 1)
                eklenecek = eklenecek*9.05
                eklenecek = int(eklenecek)
                print("dereceye eklenilmesi  gereken:(n) ",eklenecek)
                eklenecekLoc = int(anlik_u_bx4) + eklenecek
                eklenecekLoc = str(eklenecekLoc)
                eklenecekLoc = ("149.") + eklenecekLoc
                eklenecekLoc = float(eklenecekLoc)
            
                const_drone4 = connected_iha4.location.global_relative_frame
                newLoc = LocationGlobalRelative(const_drone4.lat,eklenecekLoc,yukseklik-1)
                if(eklenecek >15):
                    connected_iha4.simple_goto(newLoc)
                    print("(iha4)-- saga dogru gidiyorum...")

                    kontrol_iha4(newLoc= newLoc)
                    time.sleep(8)
                
                

            
                #goto_iha2(0,eklenecek)
            else:
                print("(iha4) 2.if(x) esit")
                print("---------------------------------------------")
            
            
            cord_guncelle_by2_by4()
            if uby2_uby4_lat < u_by and anlik_u_by2 <= anlik_u_by4 :                    # y ekseninde drone4, drone2 ' nin gerisinde ve istenilen mesafeden az ise ise;
                print(" (iha4) 1.if y eksenindeki anlik uzaklik : ",uby2_uby4_lat)
                eklenecek = u_by - uby2_uby4_lat
                eklenecek = round(eklenecek,1)
                eklenecek = eklenecek*9.05
                eklenecek = int(eklenecek)
                print("(iha4) derece ile toplanilmasi  gereken:(f) ",eklenecek) 
                eklenecekLoc = int(anlik_u_by4) + (eklenecek) + (eklenecek)
                eklenecekLoc = str(eklenecekLoc)
                eklenecekLoc = ("-35.") + eklenecekLoc
                eklenecekLoc = float(eklenecekLoc)
                print("son:",eklenecekLoc)
                
                const_drone4 = connected_iha4.location.global_relative_frame
                newLoc = LocationGlobalRelative(eklenecekLoc,const_drone4.lon,yukseklik-1)
                if(abs(eklenecek) >9):
                    connected_iha4.simple_goto(newLoc)
                    print("(iha4)-- geri dogru gidiyorum...")

                    kontrol_iha4(newLoc= newLoc)
                    time.sleep(8)
            
            
            cord_guncelle_by2_by4()
            if uby2_uby4_lat < u_by and anlik_u_by2 > anlik_u_by4:                   #drone4 , drone2 'nin onunde ise ve istenilen uzakliktan az ise;
                print(" (iha4) 1.if y eksenindeki anlik uzaklik : ", uby2_uby4_lat)
                eklenecek = u_by - uby2_uby4_lat
                eklenecek = round(eklenecek, 1)
                eklenecek = eklenecek * 9.05
                eklenecek = int(eklenecek)
                conv_v2 = u_by *9.05
                conv_v2 = int(conv_v2)

                conv = uby2_uby4_lat * 9.05
                conv = int(conv)
                eklenecek = conv_v2 + conv
                print("(iha4) derece ile toplanilmasi  gereken:(b) ", eklenecek)
                eklenecekLoc = int(anlik_u_by4) - (-eklenecek)
                eklenecekLoc = str(eklenecekLoc)
                eklenecekLoc = ("-35.") + eklenecekLoc
                eklenecekLoc = float(eklenecekLoc)
                print("son:", eklenecekLoc)

                const_drone4 = connected_iha4.location.global_relative_frame
                newLoc = LocationGlobalRelative(eklenecekLoc, const_drone4.lon, yukseklik-1)
                if (abs(eklenecek) > 9):
                    connected_iha4.simple_goto(newLoc)
                    print("(iha4)-- geri dogru gidiyorum...")

                    kontrol_iha4(newLoc=newLoc)
                    time.sleep(8)
                
                
                


                print("----------------------------------------------")
                #goto_iha2(-eklenecek,0)
            else:
                print("(iha4) 1.if (y) esit")
            
            cord_guncelle_by2_by4()
            if uby2_uby4_lat > u_by and anlik_u_by2 <= anlik_u_by4:               # y ekseninde drone4, drone2 ' nin gerisinde ve istenilen uzakliktan fazla ise;
                print("2.if y eksenindeki anlik uzaklik : ",uby2_uby4_lat)
                eklenecek = u_by - uby2_uby4_lat
                eklenecek = round(eklenecek,1)
                eklenecek = eklenecek*9.05
                eklenecek = int(eklenecek)
                print("dereceden cikarilmasi  gereken:(p) ",eklenecek)
                eklenecekLoc = int(anlik_u_by4) - (-eklenecek)
                eklenecekLoc = str(eklenecekLoc)
                eklenecekLoc = ("-35.") + eklenecekLoc
                eklenecekLoc = float(eklenecekLoc)
                print("son:",eklenecekLoc)

                const_drone4 = connected_iha4.location.global_relative_frame
                newLoc = LocationGlobalRelative(eklenecekLoc,const_drone4.lon,yukseklik-1)
                if(abs(eklenecek) >9): 
                    connected_iha4.simple_goto(newLoc)
                    print("(iha4)-- ileri dogru gidiyorum...")

                    kontrol_iha4(newLoc= newLoc)
                    time.sleep(8)
            
            cord_guncelle_by2_by4()
            if uby2_uby4_lat > u_by and anlik_u_by2 > anlik_u_by4:
                print("(iha4) 2.if y eksenindeki anlik uzaklik : ", uby2_uby4_lat)
                eklenecek =  uby2_uby4_lat - u_by 
                conv = uby2_uby4_lat * 9.05
                conv = int(conv)
                conv_v2 = u_by *9.05
                conv_v2 = int(conv_v2)
                eklenecek = round(eklenecek, 1)
                eklenecek = eklenecek * 9.05
                eklenecek = int(eklenecek)
                eklenecek = conv + conv_v2
                print("dereceden cikarilmasi  gereken: (h) ", eklenecek)
                eklenecekLoc = int(anlik_u_by4) + (eklenecek)
                eklenecekLoc = str(eklenecekLoc)
                eklenecekLoc = ("-35.") + eklenecekLoc
                eklenecekLoc = float(eklenecekLoc)
                print("son:", eklenecekLoc)

                const_drone4 = connected_iha4.location.global_relative_frame
                newLoc = LocationGlobalRelative(eklenecekLoc, const_drone4.lon, yukseklik-1)
                if (abs(eklenecek) > 9):
                    connected_iha4.simple_goto(newLoc)
                    print("(iha4)-- geri dogru gidiyorum...")

                    kontrol_iha4(newLoc=newLoc)
                    time.sleep(8)

                
                


                print("----------------------------------------------")
                #goto_iha2(-eklenecek,0)
            else:
                print("(iha4) 2.if (y) esit")


            

            print("-------------------------------------------------------")
            print("sol serit olusturuldu")
            print("-------------------------------------------------------")


            anlik_u_bx1 = str(connected_iha.location.global_relative_frame.lon) #drone1 'nin lon(x) ekseninde anlik degeri
            anlik_u_by1 = str(connected_iha.location.global_relative_frame.lat) #drone1 'nin lat(y) ekseninde anlik degeri

            anlik_u_bx2 = str(connected_iha2.location.global_relative_frame.lon) #drone2 'nin lon(x) ekseninde anlik degeri
            anlik_u_by2 = str(connected_iha2.location.global_relative_frame.lat) #drone2 'nin lat(y) ekseninde anlik degeri

            anlik_u_bx4 = str(connected_iha4.location.global_relative_frame.lon) #drone4 'nin lon(x) ekseninde anlik degeri
            anlik_u_by4 = str(connected_iha4.location.global_relative_frame.lat)  # drone4 'un lat(y) ekseninde anlik degeri

            anlik_u_bx1 = anlik_u_bx1.replace("149.","")
            anlik_u_bx2 = anlik_u_bx2.replace("149.","")
            anlik_u_bx4 = anlik_u_bx4.replace("149.","")

            anlik_u_by1 = anlik_u_by1.replace("-35.","")
            anlik_u_by2 = anlik_u_by2.replace("-35.","")
            anlik_u_by4 = anlik_u_by4.replace("-35.","")


            print(len(anlik_u_bx1))
            print(len(anlik_u_by1))
            

            if len(anlik_u_bx1)==5:  
                print("5 hane")
                anlik_u_bx1 = anlik_u_bx1 + ("0")
            
            if len(anlik_u_bx2)==5:  
                print("5 hane")
                anlik_u_bx2 = anlik_u_bx2 + ("0")
            
            if len(anlik_u_bx4)==5:  
                print("5 hane")
                anlik_u_bx4 = anlik_u_bx4 + ("0")
            
            
            if len(anlik_u_by1)==5:  
                print("5 hane")
                anlik_u_by1 = anlik_u_by1 + ("0")
            
            if len(anlik_u_by2)==5:  
                print("5 hane")
                anlik_u_by2 = anlik_u_by2 + ("0")

            
            if len(anlik_u_by4)==5:  
                print("5 hane")
                anlik_u_by4 = anlik_u_by4 + ("0")

            if len(anlik_u_bx1) ==7:
                anlik_u_bx1 = anlik_u_bx1[:6]

            if len(anlik_u_bx2) ==7:
                anlik_u_bx2 = anlik_u_bx2[:6]

            if len(anlik_u_bx4) == 7:
                anlik_u_bx4 = anlik_u_bx4[:6]

            if len(anlik_u_by1) ==7:
                anlik_u_by1 = anlik_u_by1[:6]

            if len(anlik_u_by2) ==7:
                anlik_u_by2 = anlik_u_by2[:6]

            if len(anlik_u_by4) ==7:
                anlik_u_by4 = anlik_u_by4[:6]


            print("iha1_lon: %s" % anlik_u_bx1)
            print("iha2_lon: %s" % anlik_u_bx2)
            print("iha4_lon: %s" % anlik_u_bx4)

            print("iha1_lat: %s" % anlik_u_by1)
            print("iha2_lat: %s" % anlik_u_by2)
            print("iha4_lat: %s" % anlik_u_by4)

            ubx1_ubx2_lon = abs(int(anlik_u_bx1) - int(anlik_u_bx2)) # drone1.lon ile drone2.lon farki
            ubx2_ubx4_lon = abs(int(anlik_u_bx2) - int(anlik_u_bx4)) # drone2.lon ile drone4.lon farki

            uby1_uby2_lat = abs(int(anlik_u_by1) - int(anlik_u_by2)) # drone1.lat ile drone2.lat farki
            uby2_uby4_lat = abs(int(anlik_u_by2) - int(anlik_u_by4)) # drone2.lat ile drone4.lat farki


            print("(derece)drone1.lon - drone2.lon :" ,ubx1_ubx2_lon)
            print("(derece)drone2.lon - drone4.lon :" ,ubx2_ubx4_lon)

        

            print("(derece)drone1.lat - drone2.lat :", uby1_uby2_lat)
            print("(derece)drone2.lat - drone4.lat :", uby2_uby4_lat)

            uby1_uby2_lat = uby1_uby2_lat / 9.05            #aradaki fark Derece cinsinden metreye donusturuldu
            uby1_uby2_lat = round(uby1_uby2_lat, 1)

            uby2_uby4_lat = uby2_uby4_lat / 9.05
            uby2_uby4_lat = round(uby2_uby4_lat,1)          #aradaki fark Derece cinsinden metreye donusturuldu

            x_drone3_eklenecek = int(anlik_u_bx2) + int(ubx1_ubx2_lon) + int(ubx1_ubx2_lon)
            x_drone3_Loc = ("149.") + str(x_drone3_eklenecek)
            x_drone3_Loc = float(x_drone3_Loc)
            print("test:%s" % x_drone3_Loc)
            y_drone3_Loc = connected_iha2.location.global_relative_frame.lat
            newLoc = LocationGlobalRelative(y_drone3_Loc, x_drone3_Loc, yukseklik+2)
            if (get_distance_metres(connected_iha3.location.global_relative_frame,newLoc)) >1.5:
            
                connected_iha3.simple_goto(newLoc)
                print("(iha3)-- konumuna gidiyor...")

                kontrol_iha3(newLoc=newLoc)
                time.sleep(3)
            
            cord_guncelle_bx2_bx4()
            #x_drone5_eklenecek = int(anlik_u_bx4) + int(ubx2_ubx4_lon) + int(ubx2_ubx4_lon) + int(ubx2_ubx4_lon) + int (ubx2_ubx4_lon)
            x_drone5_eklenecek = abs(int(anlik_u_bx1) - int(anlik_u_bx4)) # drone1.lon ile drone4.lon farki
            print("fark:%s"%x_drone5_eklenecek)
            x_drone5_eklenecek = int(anlik_u_bx4) + int(x_drone5_eklenecek) + int(x_drone5_eklenecek)
            print("test2:%s" %x_drone5_eklenecek)
            x_drone5_Loc = ("149.") + str(x_drone5_eklenecek)
            x_drone5_Loc = float(x_drone5_Loc)
                
            y_drone5_Loc = connected_iha4.location.global_relative_frame.lat

            newLoc = LocationGlobalRelative(y_drone5_Loc, x_drone5_Loc, yukseklik-2)
            if (get_distance_metres(connected_iha5.location.global_relative_frame,newLoc)) >1.5:
                connected_iha5.simple_goto(newLoc)
                print("(iha5)-- konumuna gidiyor...")

                kontrol_iha5(newLoc=newLoc)
                time.sleep(3)



            print("{}.tekrar".format(i))  

    rotate_45()
    time.sleep(15)



          

formasyon(6,55)



print("FORMASYON OLUSTURULDU")
time.sleep(1)
newLoc2  = LocationGlobalRelative(connected_iha2.location.global_relative_frame.lat, connected_iha2.location.global_relative_frame.lon, yukseklik)
newLoc3  = LocationGlobalRelative(connected_iha3.location.global_relative_frame.lat, connected_iha3.location.global_relative_frame.lon, yukseklik)
newLoc4  = LocationGlobalRelative(connected_iha4.location.global_relative_frame.lat, connected_iha4.location.global_relative_frame.lon, yukseklik)
newLoc5 = LocationGlobalRelative(connected_iha5.location.global_relative_frame.lat, connected_iha5.location.global_relative_frame.lon, yukseklik)


connected_iha2.simple_goto(newLoc2)
connected_iha3.simple_goto(newLoc3)
connected_iha4.simple_goto(newLoc4)
connected_iha5.simple_goto(newLoc5)

time.sleep(5)

#ileri_hareket_etme(250)



hedefe_git(-35.362350,149.162800,55)
#hedefe_git(connected_iha.location.global_relative_frame.lat,connected_iha.location.global_relative_frame.lon,70)
arama_algoritm(10,170,yukseklik=yukseklik)
print("Suru hedefe ulasti v2")
print("sinyal:",nesne.sinyal)




