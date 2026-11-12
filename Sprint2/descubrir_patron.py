import cv2
import glob

# Cargar la primera imagen
imagenes = glob.glob('./Imagenes_calibracion/*.jpg')
if not imagenes:
    print("No se encontraron imágenes en ./Imagenes_calibracion/")
    exit()

img_path = imagenes[0]
print(f"Analizando imagen de prueba: {img_path}...")
img = cv2.imread(img_path)
gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)

encontrado = False

# Probar automáticamente combinaciones entre 4 y 15
for cols in range(4, 16):
    for rows in range(4, 16):
        try:
            # Algoritmo SB (resistente a fondos complejos)
            ret, corners = cv2.findChessboardCornersSB(gray, (cols, rows), cv2.CALIB_CB_EXHAUSTIVE)
        except AttributeError:
            ret, corners = cv2.findChessboardCorners(gray, (cols, rows))

        if ret:
            print(f"\n¡¡¡PATRÓN DETECTADO CON ÉXITO!!!")
            print(f"COLUMNAS_TABLERO = {cols}")
            print(f"FILAS_TABLERO = {rows}")
            encontrado = True
            break
    if encontrado:
        break

if not encontrado:
    print("\nNo se encontró una combinación válida automáticamente.")
