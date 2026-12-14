% VER_SIMULACAO  Gráficos e animação da simulação das manobras (Parte 2).
% Não precisa de toolboxes. Gera primeiro os CSV, na pasta atlascar_g9:
%   python -m g9.simulation --scenario all --output results
% Depois carrega em Run, ou escreve na janela de comandos, por exemplo:
%   ver_simulacao               % anima a ultrapassagem
%   ver_simulacao("blocked", 2) % outro cenário, mais devagar
%
% Argumentos (opcionais):
%   cenario   "follow", "overtake", "blocked" ou "dropout" (por omissão "overtake")
%   acelerar  mostra uma em cada N amostras de 0,05 s (por omissão 4)
function ver_simulacao(cenario, acelerar)
if nargin < 1, cenario = "overtake"; end
if nargin < 2, acelerar = 4; end
cenario = string(cenario);

raiz  = fileparts(fileparts(mfilename('fullpath')));
pasta = fullfile(raiz, 'results');
cenarios = ["follow", "overtake", "blocked", "dropout"];
nomes    = ["Seguimento", "Ultrapassagem", "Faixa esquerda ocupada", "Perda de dados"];

% ---------- 1. Gráficos dos quatro cenários ----------
figure('Name', 'Simulação: resumo dos cenários');
for c = 1:numel(cenarios)
    T = lerCenario(pasta, cenarios(c));
    subplot(3, 1, 1); hold on; plot(T.t, T.speed, 'DisplayName', nomes(c));
    subplot(3, 1, 2); hold on; plot(T.t, T.y, 'DisplayName', nomes(c));
    subplot(3, 1, 3); hold on; plot(T.t, T.gap, 'DisplayName', nomes(c));
end
subplot(3, 1, 1); ylabel('Velocidade (m/s)'); grid on; legend('Location', 'best');
subplot(3, 1, 2); ylabel('Posição lateral y (m)'); grid on;
subplot(3, 1, 3); ylabel('Distância ao veículo da frente (m)'); xlabel('Tempo (s)'); grid on;

% ---------- 2. Animação em vista de topo ----------
T = lerCenario(pasta, cenario);
fig = figure('Name', "Simulação: " + nomes(cenarios == cenario));
ax = axes(fig); hold(ax, 'on'); axis(ax, 'equal'); grid(ax, 'on');
xlabel(ax, 'x (m)'); ylabel(ax, 'y (m)');
% Faixa inicial centrada em y = 0 e faixa da esquerda em y = 3,5 m.
plot(ax, [-20 300], [-1.75 -1.75], 'k-', 'LineWidth', 1.5);
plot(ax, [-20 300], [ 1.75  1.75], 'k--');
plot(ax, [-20 300], [ 5.25  5.25], 'k-', 'LineWidth', 1.5);
trajetoria = plot(ax, NaN, NaN, ':', 'Color', [0.2 0.4 0.9]);
ego = patch(ax, 'XData', 0, 'YData', 0, 'FaceColor', [0.2 0.5 0.9]);
outros = gobjects(0);
ylim(ax, [-4 8]);

for k = 1:acelerar:height(T)
    if ~ishghandle(fig), break; end
    delete(outros); outros = gobjects(0);
    for v = obstaculos(cenario, T.t(k))   % uma coluna [x; y] por veículo
        [px, py] = caixa(v(1), v(2), 0);
        outros(end+1) = patch(ax, 'XData', px, 'YData', py, 'FaceColor', [0.55 0.55 0.55]); %#ok<SAGROW>
    end
    [px, py] = caixa(T.x(k), T.y(k), T.yaw(k));
    set(ego, 'XData', px, 'YData', py);
    set(trajetoria, 'XData', T.x(1:k), 'YData', T.y(1:k));
    xlim(ax, T.x(k) + [-15 40]);
    title(ax, sprintf('t = %.1f s   v = %.2f m/s   estado: %s', T.t(k), T.speed(k), T.state(k)), ...
          'Interpreter', 'none');
    drawnow; pause(0.02);
end
end

% ---------- funções locais ----------
function T = lerCenario(pasta, nome)
    ficheiro = fullfile(pasta, nome + ".csv");
    if ~isfile(ficheiro)
        error("Falta %s. Corre primeiro: python -m g9.simulation --scenario all --output results", ficheiro);
    end
    opts = detectImportOptions(ficheiro);
    opts = setvartype(opts, 'state', 'string');
    T = readtable(ficheiro, opts);   % gap vazio (sem veículo à frente) fica NaN
end

function V = obstaculos(nome, t)
    % Os mesmos veículos que g9/simulation.py (scenario_objects): [x; y] por coluna.
    switch nome
        case "follow"
            if t < 12,     x = 30 + 3*t;
            elseif t < 14, x = 66 + 3*(t-12) - 0.5*(t-12)^2;
            elseif t < 20, x = 70 + (t-14);
            else,          x = 76 + 2.5*(t-20);
            end
            V = [x; 0];
        case "blocked"
            V = [38 36; 0 3.5];
        otherwise
            V = [38; 0];
    end
end

function [px, py] = caixa(x, y, yaw)
    % Retângulo de 4,2 m x 1,8 m, como Vehicle em g9/simulation.py.
    cantos = [-2.1 -0.9; 2.1 -0.9; 2.1 0.9; -2.1 0.9];
    R = [cos(yaw) -sin(yaw); sin(yaw) cos(yaw)];
    p = (R * cantos')';
    px = p(:, 1) + x; py = p(:, 2) + y;
end
