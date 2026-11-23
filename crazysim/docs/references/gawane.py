# -*- coding: utf-8 -*-
"""
Created on Tue Nov  3 10:51:46 2026

@author: labse
"""

import sys
import matplotlib as plt
plt.use('Qt5Agg')
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCavas
from matplotlib.figure import Figure
import matplotlib.ticker as ticker
import queue


from PyQt5.QtWidgets import QApplication, QWidget, QMainWindow,QPushButton,QAction
from PyQt5.QtWidgets import QHeaderView,QLabel, QLineEdit,QTableWidget,QTableWidgetItem,QVBoxLayout,QHBoxLayout
from PyQt5.QtWidgets import QTabWidget, QFrame, QComboBox, QGroupBox, QSpacerItem,QSizePolicy, QFormLayout, QScrollArea
from PyQt5 import QtGui, QtCore
from PyQt5.QtCore import QThread, pyqtSlot
from PyQt5 import uic
from PyQt5.QtGui import QPainter,QStandardItemModel,QIcon #cores grafico,  , icone da janela
from PyQt5.Qt import Qt #cores grafico,  , icone da janela


import argparse
import logging
import numpy as np
from threading import Event

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.mem import LighthouseBsGeometry
from cflib.crazyflie.mem import LighthouseMemHelper
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.localization import LighthouseBsGeoEstimator
from cflib.localization import LighthouseSweepAngleAverageReader
from cflib.utils import uri_helper
from cflib.crazyflie.mem import LighthouseBsCalibration
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncLogger import SyncLogger
# Press the green button in the gutter to run the script.
import logging
from threading import Event
import time










class Estimator:
    def __init__(self):
        self.sensor_vectors_all = None
        self.collection_event = Event()
        self.write_event = Event()

    def angles_collected_cb(self, angles):
        self.sensor_vectors_all = angles
        self.collection_event.set()

    def write_done_cb(self, success):
        if not success:
            print("Write to CF failed!")
        self.write_event.set()

    def estimate(self, uri, do_write):
        cf = Crazyflie(rw_cache='./cache')
        with SyncCrazyflie(uri, cf=cf) as scf:
            print("Reading sensor data...")
            sweep_angle_reader = LighthouseSweepAngleAverageReader(scf.cf, self.angles_collected_cb)
            sweep_angle_reader.start_angle_collection()
            self.collection_event.wait()

            print("Estimating position of base stations...")
            geometries = {}
            estimator = LighthouseBsGeoEstimator()
            self.list_origin =[]
            self.list_rotation = []
            for id in sorted(self.sensor_vectors_all.keys()):
                average_data = self.sensor_vectors_all[id]
                sensor_data = average_data[1]
                rotation_bs_matrix, position_bs_vector = estimator.estimate_geometry(sensor_data)
                is_valid = estimator.sanity_check_result(position_bs_vector)
                if is_valid:
                    geo = LighthouseBsGeometry()
                    geo.rotation_matrix = rotation_bs_matrix
                    geo.origin = position_bs_vector
                    geo.valid = True

                    geometries[id] = geo
                    self.list_origin.append(geo.origin)
                    self.list_rotation.append(geo.rotation_matrix)
                    self.print_geo(rotation_bs_matrix, position_bs_vector, is_valid)
                else:
                    print("Warning: could not find valid solution for " + id + 1)

                print()

            if do_write:
                print("Uploading geo data to CF")
                helper = LighthouseMemHelper(scf.cf)
                helper.write_geos(geometries, self.write_done_cb)
                self.write_event.wait()

    def print_geo(self, rotation_cf, position_cf, is_valid):
        print('C-format')
        if is_valid:
            valid_c = 'true'
        else:
            valid_c = 'false'

        print('{.valid = ' + valid_c + ', .origin = {', end='')
        for i in position_cf:
            print("{:0.6f}, ".format(i), end='')

        print("}, .mat = {", end='')

        for i in rotation_cf:
            print("{", end='')
            for j in i:
                print("{:0.6f}, ".format(j), end='')
            print("}, ", end='')

        print("}},")

        print()
        print('python-format')
        print('geo = LighthouseBsGeometry()')
        print('geo.origin =', np.array2string(position_cf, separator=','))
        print('geo.rotation_matrix = [', end='')
        for row in rotation_cf:
            print(np.array2string(row, separator=','), end='')
            print(', ', end='')
        print(']')
        print('geo.valid =', is_valid)

class WriteMem:
    def __init__(self, uri, geo_dict, calib_dict):
        self._event = Event()

        with SyncCrazyflie(uri, cf=Crazyflie(rw_cache='./cache')) as scf:
            helper = LighthouseMemHelper(scf.cf)

            helper.write_geos(geo_dict, self._data_written)
            self._event.wait()

            self._event.clear()

            helper.write_calibs(calib_dict, self._data_written)
            self._event.wait()

    def _data_written(self, success):
        if success:
            print('Data written')
        else:
            print('Write failed')

        self._event.set()

logging.basicConfig(level=logging.ERROR)

############################ CLASSES THREADS (RONDAM JUNTO COM A INTEFACE SEM INTERROMPE-LA) ##########################
class Leitura(QThread):
    def __init__(self,uri):
        QThread.__init__(self)
        self.uri = uri
        self.log_conf = LogConfig(name='Position', period_in_ms=500)
        self.log_conf.add_variable('kalman.stateX', 'float')
        self.log_conf.add_variable('kalman.stateY', 'float')
        self.log_conf.add_variable('kalman.stateZ', 'float')
        cflib.crtp.init_drivers()
        self.TAG_READ = False
        self.listx = []
        self.listy = []
        self.listz = []
    def run(self):
        print('inicinado drivers')

        with SyncCrazyflie(self.uri, cf=Crazyflie(rw_cache='./cache')) as scf:
            while self.TAG_READ:
                self.simple_log(scf)
                time.sleep(0.1)
    def simple_log(self,scf):
        with SyncLogger(scf, self.log_conf) as logger:
            for log_entry in logger:
                timestamp = log_entry[0]
                data = log_entry[1]
                logconf_name = log_entry[2]
                x = data['kalman.stateX']
                y = data['kalman.stateY']
                z = data['kalman.stateZ']
                self.listx.append(x)
                self.listy.append(y)
                self.listz.append(z)
                print('---------------------------------------------------')

                print(f'{timestamp}, x = {x}, y = {y}, z= {z}')
                break


class Worker(QtCore.QRunnable):
    def __init__(self, funcation, *args,**kwargs):
        super(Worker, self).__init__()
        self.function = funcation
        self.args = args
        self.kwargs = kwargs
    @pyqtSlot()
    def run(self):
        self.function(*self.args,**self.kwargs)
################################################################################################################
class DroneCrazyflie(QMainWindow):
    def __init__(self,widget):
        super().__init__()
        self.setWindowTitle('Crazyflie')
        self.resize(1200,700)

        self.setCentralWidget(w)

class MplCancas(FigureCavas):
    def __init__(self, parent = None, width=4, height = 4, dpi = 100):
        fig = Figure(figsize=(width,height),dpi=dpi)
        self.axes = fig.add_subplot(111, projection='3d')
        self.axes.set_xlim(-2,2)
        self.axes.set_ylim(-2, 2)
        self.axes.set_zlim(0, 2.5)
        self.axes.set_xlabel('X (m)')
        self.axes.set_ylabel('Y (m)')
        self.axes.set_zlabel('Z (m)')
        super(MplCancas, self).__init__(fig)
        fig.tight_layout()

class inteface(QWidget):

    def __init__(self):
        super().__init__()
        self.thread = QThread()
        #  Fontes
        font14 = QtGui.QFont()
        font14.setPointSize(14)
        font12 = QtGui.QFont()
        font12.setPointSize(10)
        font10 = QtGui.QFont()
        font10.setPointSize(10)
        ### plot 3d ################################
        self.figwidget = QWidget()
        self.threadfig = QtCore.QThreadPool()
        self.threadread = QtCore.QThreadPool()
        self.canvas = MplCancas(self, width=12,height=7, dpi=100)   # instanciando a classe
        self.espace_5 = QSpacerItem(10, 300, QSizePolicy.Minimum, QSizePolicy.Minimum)
        # divisão da tela
        self.frame_principal = QFrame()
        self.layoutFrame = QHBoxLayout(self.frame_principal)

        self.layout_esq = QVBoxLayout()
        self.layout_dir = QVBoxLayout()

        self.lab_geometry = QLabel('Ler Geometria do VR')
        self.lab_geometry.setFont(font10)
        self.txt_geometry = QLineEdit()
        self.txt_geometry.setText('radio://0/80/2M/E7E7E7E701')
        self.txt_geometry.setFont(font10)
        self.but_geometry = QPushButton('Ler Geometria VR')
        self.but_geometry.setFont(font10)
        self.but_geometry.clicked.connect(self.clicked_but_geometry)

        self.lab_escr_geo = QLabel('Escrever nos drone central')
        self.lab_escr_geo.setFont(font10)
        self.txt_escr_geo = QLineEdit()
        self.txt_escr_geo.setFont(font10)
        self.txt_escr_geo.setText('radio://0/80/2M/E7E7E7E701')
        self.but_escr_geo = QPushButton('Enviar dados do Geometry')
        self.but_escr_geo.setFont(font10)
        self.but_escr_geo.clicked.connect(self.clicked_but_escr_geo)

        self.lab_leitura_config_kalman = QLabel('Configura estimador Kalman')
        self.lab_leitura_config_kalman.setFont(font10)
        self.but_leitura_config_kalman = QPushButton('Adicionar log Kalman')
        self.but_leitura_config_kalman.setFont(font10)
        self.but_leitura_config_kalman.clicked.connect(self.clicked_but_add_log_kalman)


        self.lab_leitura_kalman = QLabel('Lendo posição Drone (Kalman')
        self.lab_leitura_kalman.setFont(font10)
        self.but_leitura_kalman = QPushButton('Start Read')
        self.but_leitura_kalman.setFont(font10)
        self.but_leitura_kalman.clicked.connect(self.clicked_but_leitura_kalman)


        self.but_stopleitura_kalman = QPushButton('Stop Read')
        self.but_stopleitura_kalman.setFont(font10)
        self.but_stopleitura_kalman.clicked.connect(self.clicked_but_stopleitura_kalmam)
        self.but_stopleitura_kalman.setEnabled(False)

        self.lab_salvar = QLabel('Salvar em arquivo:')
        self.lab_salvar.setFont(font10)
        self.txt_salvar = QLineEdit()
        self.txt_salvar.setText('data_aquisition.txt')
        self.txt_salvar.setFont(font10)
        self.but_salvar = QPushButton('Salvar')
        self.but_salvar.setFont(font10)
        self.but_salvar.clicked.connect(self.clicked_but_salvar)
        #self.but_salvar.setEnabled(False)




        self.layoutFrame.addLayout(self.layout_esq,30)
        self.layoutFrame.addLayout(self.layout_dir,70)
        self.setLayout(self.layoutFrame)
        # ###########################################################################
        # LAdo esquerdo da tela
        self.layout_esq.addWidget(self.lab_geometry)
        self.layout_esq.addWidget(self.txt_geometry)
        self.layout_esq.addWidget(self.but_geometry)

        self.layout_esq.addWidget(self.lab_escr_geo)
        self.layout_esq.addWidget(self.txt_escr_geo)
        self.layout_esq.addWidget(self.but_escr_geo)

        self.layout_esq.addWidget(self.lab_leitura_config_kalman)
        self.layout_esq.addWidget(self.but_leitura_config_kalman)

        self.layout_esq.addWidget(self.lab_leitura_kalman)
        self.layout_esq.addWidget(self.but_leitura_kalman)
        self.layout_esq.addWidget(self.but_stopleitura_kalman)

        self.layout_esq.addWidget(self.lab_salvar)
        self.layout_esq.addWidget(self.txt_salvar)
        self.layout_esq.addWidget(self.but_salvar)

        self.layout_esq.addItem(self.espace_5)
        self.layout_dir.addWidget(self.figwidget)
        self.layout_dir.addWidget(self.canvas)
        #self.update_plot()

        self.sequence = [
            (0, 0, 0.5),
            (0, 0, 0.7),
            (0, 0, 0.5),
            (0, 0, 0.3),
            (0, 0, 0.2),
            (0, 0, 0.1),
        ]



       
    ##################### FUNÇÕES DE CALIBRAÇÃO GEOMETRY DO VR STEAM ###################################################
    def clicked_but_salvar(self):
        nome = self.txt_salvar.text()
        directory = "C:\Gaw1\\"
        filepath = directory + nome
        with open(filepath,'a') as arquivo:
            arquivo.write('Sequencia de X, Y, Z, Roll, Pitch, Thrust:')
            arquivo.write('\n')
            arquivo.write('\n')
        
        i = 0
        while i<len(self.listx):
            with open(filepath,'a') as arquivo:
                arquivo.write(str(self.listx[i]))
                arquivo.write('   ')
                arquivo.write(str(self.listy[i]))
                arquivo.write('   ')
                arquivo.write(str(self.listz[i]))
                arquivo.write('   ')
                arquivo.write(str(self.listroll[i]))
                arquivo.write('   ')
                arquivo.write(str(self.listpitch[i]))
                arquivo.write('   ')
                arquivo.write(str(self.listthrust[i]))
                arquivo.write('\n')
            i=i+1

    def clicked_but_geometry(self):
        print('teste')
        parser = argparse.ArgumentParser()
        uri = self.txt_geometry.text()#'radio://0/80/2M/E7E7E7E701'
        parser.add_argument("--uri", help="uri to use when connecting to the Crazyflie. Default: " + uri)
        parser.add_argument("--write", help="upload the calculated geo data to the Crazflie", action="store_true")
        args = parser.parse_args()
        if args.uri:
            uri = args.uri

        # Only output errors from the logging framework
        logging.basicConfig(level=logging.ERROR)
        cflib.crtp.init_drivers(enable_debug_driver=False)

        self.estimator = Estimator()
        self.estimator.estimate(uri, args.write)
        #self.estimator.list_origin
        print(self.estimator.list_rotation[0])

    def clicked_but_escr_geo(self):
        uri = uri_helper.uri_from_env(default=self.txt_escr_geo.text())

        # Initialize the low-level drivers
        cflib.crtp.init_drivers()

        bs1geo = LighthouseBsGeometry()
        bs1geo.origin = self.estimator.list_origin[0]#[2.19061067, -0.13266768, 2.35567797]
        bs1geo.rotation_matrix = self.estimator.list_rotation[0]#[[-0.76377843, -0.02707372, -0.64491047], [0.0242296, -0.99961836, 0.01326904],
                                  #[-0.64502359, -0.00549132, 0.76414293], ]
        bs1geo.valid = True

        bs2geo = LighthouseBsGeometry()
        bs2geo.origin = self.estimator.list_origin[1]#[-2.4114525, -0.2455847, 2.0829653]
        bs2geo.rotation_matrix = self.estimator.list_rotation[1]#[[0.8963712, 0.00219127, 0.44329884], [0.00801268, 0.99974433, -0.02114387],
                                  #[-0.44323184, 0.02250477, 0.89612447], ]
        bs2geo.valid = True

        bs1calib = LighthouseBsCalibration()
        bs1calib.sweeps[0].phase = 1.0
        bs1calib.sweeps[0].tilt = 2.0
        bs1calib.sweeps[0].curve = 3.0
        bs1calib.sweeps[0].gibmag = 4.0
        bs1calib.sweeps[0].gibphase = 5.0
        bs1calib.sweeps[0].ogeemag = 6.0
        bs1calib.sweeps[0].ogeephase = 7.0
        bs1calib.sweeps[1].phase = 1.1
        bs1calib.sweeps[1].tilt = 2.1
        bs1calib.sweeps[1].curve = 3.1
        bs1calib.sweeps[1].gibmag = 4.1
        bs1calib.sweeps[1].gibphase = 5.1
        bs1calib.sweeps[1].ogeemag = 6.1
        bs1calib.sweeps[1].ogeephase = 7.1
        bs1calib.uid = 1234
        bs1calib.valid = True

        bs2calib = LighthouseBsCalibration()
        bs2calib.sweeps[0].phase = 1.5
        bs2calib.sweeps[0].tilt = 2.5
        bs2calib.sweeps[0].curve = 3.5
        bs2calib.sweeps[0].gibmag = 4.5
        bs2calib.sweeps[0].gibphase = 5.5
        bs2calib.sweeps[0].ogeemag = 6.5
        bs2calib.sweeps[0].ogeephase = 7.5
        bs2calib.sweeps[1].phase = 1.51
        bs2calib.sweeps[1].tilt = 2.51
        bs2calib.sweeps[1].curve = 3.51
        bs2calib.sweeps[1].gibmag = 4.51
        bs2calib.sweeps[1].gibphase = 5.51
        bs2calib.sweeps[1].ogeemag = 6.51
        bs2calib.sweeps[1].ogeephase = 7.51
        bs2calib.uid = 9876
        bs2calib.valid = True

        # Note: base station ids (channels) are 0-indexed
        geo_dict = {0: bs1geo, 1: bs2geo}
        calib_dict = {0: bs1calib, 1: bs2calib}

        WriteMem(uri, geo_dict, calib_dict)

    def clicked_but_add_log_kalman(self):
        cflib.crtp.init_drivers()
        uri = self.txt_escr_geo.text()
        with SyncCrazyflie(uri, cf=Crazyflie(rw_cache='./cache')) as scf:
            self.reset_estimator(scf)
            #self.leitura_config_kalman(scf)

    def clicked_but_leitura_kalman(self):
        self.uri = self.txt_escr_geo.text()
        self.log_conf = LogConfig(name=['Position','Stabilizer'], period_in_ms=50)
        self.log_conf.add_variable('kalman.stateX', 'float')
        self.log_conf.add_variable('kalman.stateY', 'float')
        self.log_conf.add_variable('kalman.stateZ', 'float')
        self.log_conf.add_variable('stabilizer.thrust', 'float')
        self.log_conf.add_variable('stabilizer.roll', 'float')
        self.log_conf.add_variable('stabilizer.pitch', 'float')
        #self.log_conf.add_variable('stabilizer.yaw', 'float')
        #self.log_conf.add_variable('stabilizer.thrust', 'float')

        #self.log_confs.add_variable('stabilizer.thrust', 'float')
        cflib.crtp.init_drivers()
        self.TAG_READ = True
        self.listx =[]
        self.listy = []
        self.listz = []
        self.listroll = []
        self.listpitch = []
        self.listthrust = []
        work1 = Worker(self.ler,)
        self.but_stopleitura_kalman.setEnabled(True)

        work = Worker(self.update_plot,)

        #with SyncCrazyflie(uri, cf=Crazyflie(rw_cache='./cache')) as scf:
        #    for i in range(10):
        #        self.simple_log(scf)
        #        time.sleep(0.1)
        print('chamando')
        #self.ler = Leitura(self.uri)
        #self.ler.TAG_READ = True
        print('criado Leitura')
        #self.ler.start()
        self.threadread.start(work1)
        self.threadfig.start(work)


    def clicked_but_stopleitura_kalmam(self):
        self.TAG_READ = False
        #self.threadread.exit()
        #self.threadfig.exit()
        print(self.listx)
        print(self.listy)
        print(self.listz)
        self.but_stopleitura_kalman.setEnabled(False)

    #################### GRAFICOS ######################################################################################
    def update_plot(self):
        print('teste')
        try:
            while self.TAG_READ:
                #print(self.listx,self.listy,self.listz)
                self.canvas.axes.plot3D(self.listx,self.listy,self.listz, color =(0,1,0.29))
                self.canvas.axes.grid(True, linestyle='--')
                self.canvas.draw()
                time.sleep(0.1)
        except:
            print('Erro ao plotar grafico')


    #################### FUNÇOES DE LEITURA DE DADOS ###################################################################

    def leitura(self):
        print('a')
        time.sleep(1)

    def leitura_config_kalman(self,scf):
        self.log_conf = LogConfig(name='Position', period_in_ms=500)
        self.log_conf.add_variable('kalman.stateX', 'float')
        self.log_conf.add_variable('kalman.stateY', 'float')
        self.log_conf.add_variable('kalman.stateZ', 'float')
        scf.cf.log.add_config(self.log_conf)

    def wait_for_position_estimator(self,scf):
        print('Waiting for estimator to find position...')

        log_config = LogConfig(name='Kalman Variance', period_in_ms=500)
        log_config.add_variable('kalman.varPX', 'float')
        log_config.add_variable('kalman.varPY', 'float')
        log_config.add_variable('kalman.varPZ', 'float')

        var_y_history = [1000] * 10
        var_x_history = [1000] * 10
        var_z_history = [1000] * 10

        threshold = 0.001

        with SyncLogger(scf, log_config) as logger:
            for log_entry in logger:
                data = log_entry[1]

                var_x_history.append(data['kalman.varPX'])
                var_x_history.pop(0)
                var_y_history.append(data['kalman.varPY'])
                var_y_history.pop(0)
                var_z_history.append(data['kalman.varPZ'])
                var_z_history.pop(0)

                min_x = min(var_x_history)
                max_x = max(var_x_history)
                min_y = min(var_y_history)
                max_y = max(var_y_history)
                min_z = min(var_z_history)
                max_z = max(var_z_history)

                # print("{} {} {}".format(max_x - min_x, max_y - min_y, max_z - min_z))

                if (max_x - min_x) < threshold and (
                        max_y - min_y) < threshold and (
                        max_z - min_z) < threshold:
                    break
        print(f'x={max_x}, y = {max_y}, z = {max_z}')

    def reset_estimator(self,scf):
        cf = scf.cf
        cf.param.set_value('kalman.resetEstimation', '1')
        time.sleep(0.1)
        cf.param.set_value('kalman.resetEstimation', '0')

        self.wait_for_position_estimator(cf)

    def simple_log(self,scf):
        with SyncLogger(scf, self.log_conf) as logger:
            for log_entry in logger:
                timestamp = log_entry[0]
                data = log_entry[1]
                logconf_name = log_entry[2]

                print('---------------------------------------------------')

                print('[%d][%s]: %s' % (timestamp, logconf_name, data))
                break

    def ler(self):
        print(self.uri)
        with SyncCrazyflie(self.uri, cf=Crazyflie(rw_cache='./cache')) as scf:
            self.run_sequence(scf)
            #while self.TAG_READ:
               # print('teste')
                #self.simple_log2(scf)
               # time.sleep(0.1)

    def simple_log2(self,scf):
        with SyncLogger(scf,self.log_conf) as logger:
            for log_entry in logger:
                timestamp = log_entry[0]
                data = log_entry[1]
                logconf_name = log_entry[2]
                x = data['kalman.stateX']
                y = data['kalman.stateY']
                z = data['kalman.stateZ']
                self.listx.append(x)
                self.listy.append(y)
                self.listz.append(z)
                self.listroll.append(data['stabilizer.roll'])
                self.listpitch.append(data['stabilizer.pitch'])
                self.listthrust.append(data['stabilizer.thrust'])

                print('---------------------------------------------------')
                #print(data)
                print(f'{timestamp}, x = {x}, y = {y}, z= {z}')
                break
    def activate_high_level_commander(scf):
        scf.cf.param.set_value('commander.enHighLevel', '1')

    def run_sequence(self,scf):
        cf = scf.cf
        # log_config = LogConfig(name='Kalman Variance', period_in_ms=500)
        # log_config.add_variable('kalman.varPX', 'float')
        # log_config.add_variable('kalman.varPY', 'float')
        # log_config.add_variable('kalman.varPZ', 'float')

        for position in self.sequence:
            print('Setting position {}'.format(position))

            x = position[0]
            y = position[1]
            z = position[2]

            for i in range(30):
                cf.commander.send_position_setpoint(x, y, z, 0) 
                # wait_for_position_estimator(scf)
                # reset_estimator(scf)
                # log_stab_callback(timestamp,data,logconf)
                self.simple_log2(scf)
                time.sleep(0.1)
                
            


if __name__ == '__main__':
    app = QApplication(sys.argv)
    w= inteface()
    demo =DroneCrazyflie(w)
    demo.show()
    sys.exit(app.exec_())