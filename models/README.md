Pesos opcionais não incluídos. O algoritmo de faixas e o HOG de peões não exigem ficheiros nesta pasta.

Para veículos, fornecer um modelo YOLOv5 COCO ONNX licenciado para o uso pretendido, com saída [1,N,85], entrada RGB letterbox 640×640 e sem NMS integrada. Definir YOLO_MODEL=/models/NOME.onnx. Guardar a origem, licença, versão e SHA-256 do ficheiro. Outros contratos ONNX não são suportados por este adaptador.
