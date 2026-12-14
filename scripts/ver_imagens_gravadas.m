% VER_IMAGENS_GRAVADAS  Mostra as imagens do Grupo 2 com as faixas e os peões.
% Não precisa de toolboxes. Usa os resultados de g9.images; gera-os primeiro,
% na pasta atlascar_g9:
%   python -m g9.images ..\..\..\ATLAS_records --output results\atlas_records
% Depois carrega em Run, ou escreve na janela de comandos, por exemplo:
%   ver_imagens_gravadas                        % todas as sessões
%   ver_imagens_gravadas("20261104_124149", 1)  % uma sessão, todas as imagens
% Fecha a janela para parar.
%
% Argumentos (todos opcionais):
%   sessao  ex.: "20261104_124149"; vazio mostra todas as sessões
%   passo   mostra uma em cada N imagens (por omissão 3)
%   pausa   segundos entre imagens (por omissão 0.05)
%   filtro  "todas", "duas" (2 linhas), "alguma" (pelo menos 1) ou "nenhuma"
function ver_imagens_gravadas(sessao, passo, pausa, filtro)
if nargin < 1, sessao = ""; end
if nargin < 2, passo = 3; end
if nargin < 3, pausa = 0.05; end
if nargin < 4, filtro = "todas"; end
sessao = string(sessao); filtro = string(filtro);

raiz    = fileparts(fileparts(mfilename('fullpath')));
res     = fullfile(raiz, 'results', 'atlas_records');
imagens = fullfile(raiz, '..', '..', '..', 'ATLAS_records');  % pasta com ATLAS_records e ATLAS_records2

frames = lerCsv(fullfile(res, 'frames.csv'),      ["frame_id", "filename", "session"]);
lanes  = lerCsv(fullfile(res, 'lanes.csv'),       "frame_id", ...
                ["left", "left_a", "left_b", "left_v_top", "right", "right_a", "right_b", "right_v_top"]);
pred   = lerCsv(fullfile(res, 'predictions.csv'), ["frame_id", "class"], ["x", "y", "w", "h", "score"]);

sel = 1:height(frames);
if sessao ~= "", sel = sel(frames.session(sel) == sessao); end
[~, jl] = ismember(frames.frame_id(sel), lanes.frame_id);
switch filtro
    case "duas",    sel = sel(lanes.left(jl) == 1 & lanes.right(jl) == 1);
    case "alguma",  sel = sel(lanes.left(jl) == 1 | lanes.right(jl) == 1);
    case "nenhuma", sel = sel(lanes.left(jl) == 0 & lanes.right(jl) == 0);
end
sel = sel(1:passo:end);
if isempty(sel), error("Não há imagens para a sessão %s.", sessao); end

fig = figure('Name', 'Imagens gravadas (Grupo 2): faixas em píxeis e peões HOG');
ax = axes(fig);
for i = sel
    if ~ishghandle(fig), break; end
    I = imread(char(fullfile(imagens, frames.filename(i))));
    h = size(I, 1);
    cla(ax); image(ax, I); axis(ax, 'image'); axis(ax, 'off'); hold(ax, 'on');

    % Linhas da faixa: u = a*v + b em píxeis (base 0, como no Python), de v_top até ao fundo.
    n = 0;
    j = find(lanes.frame_id == frames.frame_id(i), 1);
    if ~isempty(j)
        if lanes.left(j) == 1
            linha(ax, lanes.left_a(j), lanes.left_b(j), lanes.left_v_top(j), h, [1 0 0]); n = n + 1;
        end
        if lanes.right(j) == 1
            linha(ax, lanes.right_a(j), lanes.right_b(j), lanes.right_v_top(j), h, [0 0.3 1]); n = n + 1;
        end
    end

    % Caixas do detetor de peões.
    P = pred(pred.frame_id == frames.frame_id(i), :);
    for r = 1:height(P)
        rectangle(ax, 'Position', [P.x(r)+1, P.y(r)+1, P.w(r), P.h(r)], ...
                  'EdgeColor', [1 0.7 0], 'LineWidth', 2);
        text(ax, P.x(r)+1, P.y(r)-6, sprintf('%s %.2f', P.class(r), P.score(r)), ...
             'Color', [1 0.7 0], 'FontWeight', 'bold', 'Interpreter', 'none');
    end

    estados = ["sem faixa", "1 linha", "2 linhas"];
    title(ax, sprintf('Sessão %s   imagem %d de %d   faixa: %s   peões: %d', ...
          frames.session(i), i, height(frames), estados(n+1), height(P)), 'Interpreter', 'none');
    drawnow; pause(pausa);
end
end

% ---------- funções locais ----------
function T = lerCsv(ficheiro, colunasTexto, colunasNumero)
    if ~isfile(ficheiro)
        error("Falta %s. Corre primeiro g9.images (ver o início deste script).", ficheiro);
    end
    opts = detectImportOptions(ficheiro, 'Delimiter', ',');
    opts = setvartype(opts, cellstr(colunasTexto), 'string');
    if nargin > 2   % colunas com células vazias: forçar número (vazio fica NaN)
        opts = setvartype(opts, cellstr(colunasNumero), 'double');
    end
    T = readtable(ficheiro, opts);
end

function linha(ax, a, b, vTop, h, cor)
    v = [vTop, h - 1];
    plot(ax, a*v + b + 1, v + 1, 'Color', cor, 'LineWidth', 3);
end
