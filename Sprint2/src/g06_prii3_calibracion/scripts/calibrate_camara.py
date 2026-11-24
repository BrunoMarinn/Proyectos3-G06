import cv2
import numpy as np
import glob
import os

# Le decimos al progrma de donde tiene que sacar las imagenes, que tipo de extension tienen, de que tamaño es el tablero y cuantas filas y columnas tiene.
CARPETA = './Imagenes_calibracion'
EXTENSION = '*.jpg'
COLUMNAS_TABLERO = 13   # Intersecciones horizontales
FILAS_TABLERO = 9       # Intersecciones verticales
TAMANO_CUADRADO_MM = 20 # Tamaño estimado en mm

# 1. Va a la carpeta de fotos y busca los archivos que cumplan con las especificaciones del principio
imagenes = sorted(glob.glob(os.path.join(CARPETA, EXTENSION)))
if not imagenes:
    print(f"Error: No se encontraron imágenes en '{CARPETA}'")
    exit()

print(f"Cargando y procesando {len(imagenes)} imágenes para la calibración...")


# Se genera una imagen de tablero de ajedrez perfecto con los datos pasados, para mas adelante relacionarlo con las imagenes
objp = np.zeros((FILAS_TABLERO * COLUMNAS_TABLERO, 3), np.float32)
objp[:, :2] = np.mgrid[0:COLUMNAS_TABLERO, 0:FILAS_TABLERO].T.reshape(-1, 2) * TAMANO_CUADRADO_MM


# Aqui se generan dos bolsas vacías. En una guardaremos los puntos perfectos en 3d y en la otra las esquinas reales que la camara vio en las fotos.
objpoints = []
imgpoints = []

h, w = cv2.imread(imagenes[0]).shape[:2]

# 2. Un bucle que lee las fotos una en una y las convierte a blanco y negro, para que el color no distraiga al ordenador.
validadas = 0
for path in imagenes:
    img = cv2.imread(path)
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    try:
        #El ordenador busca si estan las 13x9 esquines cruzadas del ajedrez en la foto
        ret, corners = cv2.findChessboardCornersSB(gray, (COLUMNAS_TABLERO, FILAS_TABLERO), cv2.CALIB_CB_EXHAUSTIVE)
    except AttributeError:
        ret, corners = cv2.findChessboardCorners(gray, (COLUMNAS_TABLERO, FILAS_TABLERO))
    
    if ret:
        #Si encuentra el tablero, guarda las esquinas de la foto en la bolsa generada antes.
        objpoints.append(objp)
        imgpoints.append(corners)
        validadas += 1

print(f"Patrón detectado con éxito en {validadas} de {len(imagenes)} fotos.")

if validadas < 3:
    print("Error: No hay suficientes detecciones para calibrar.")
    exit()

# 3. Calcular la matriz de la cámara y coeficientes de distorsión
focal = w
camera_matrix_init = np.array([[focal, 0, w/2.0], [0, focal, h/2.0], [0, 0, 1.0]], dtype=np.float64)
flags = cv2.CALIB_USE_INTRINSIC_GUESS + cv2.CALIB_FIX_PRINCIPAL_POINT + cv2.CALIB_ZERO_TANGENT_DIST + cv2.CALIB_FIX_K3


#Compara las esquinas torcidas de las fotos con el tablero perfecto e inventa la fórmula para corregir la vista.
ret, camera_matrix, dist_coeffs, rvecs, tvecs = cv2.calibrateCamera(
    objpoints, imgpoints, (w, h), camera_matrix_init, None, flags=flags
)

# 4. GUARDAR EL ARCHIVO .YML EXIGIDO
archivo_yml = "camera_calibration.yml"
fs = cv2.FileStorage(archivo_yml, cv2.FILE_STORAGE_WRITE)
fs.write("camera_matrix", camera_matrix)
fs.write("distortion_coefficients", dist_coeffs)
fs.release()

print(f"\n¡ÉXITO! Se ha generado el archivo de calibración '{archivo_yml}'")
print(f"Error medio de precisión: {ret:.3f} píxeles")
