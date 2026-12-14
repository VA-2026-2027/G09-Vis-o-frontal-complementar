% Optional offline MATLAB example. Requires ROS Toolbox R2024a or later.
% Main reusable processing implementation is the ROS 2 container.
if exist("ros2bagreader", "file") == 0
    error(['Este script precisa da ROS Toolbox (R2024a ou posterior), que não está instalada. ' ...
           'Instala-a em Home > Add-Ons > Get Add-Ons > ROS Toolbox, se a tua licença a incluir. ' ...
           'Sem ela, usa scripts/ver_imagens_gravadas.m e scripts/ver_simulacao.m, que não precisam de toolboxes.']);
end
% Por omissão abre a bag sintética de demonstração incluída no projeto.
bagPath = fullfile(fileparts(fileparts(mfilename('fullpath'))), "data", "bag_smoke_verified");
topic = "/sensors/camera_front/image_raw/compressed";
bag = ros2bagreader(bagPath);
selected = select(bag,"Topic",topic);
batchSize = 100;
for first = 1:batchSize:selected.NumMessages
    last = min(first+batchSize-1,selected.NumMessages);
    messages = readMessages(selected,first:last);
    for k = 1:numel(messages)
        msg = messages{k};
        img = rosReadImage(msg);
        timestamp = double(msg.header.stamp.sec) + double(msg.header.stamp.nanosec)*1e-9;
        imshow(img); title(sprintf("t %.3f s",timestamp)); drawnow;
    end
end
