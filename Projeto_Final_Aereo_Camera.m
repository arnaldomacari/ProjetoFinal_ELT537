clc, clear, close all

%% Looking for and adding the root directory
FolderCurrent = which(mfilename);
FolderKey = '/AuRoRA_beta';
FolderRootId = strfind(FolderCurrent,FolderKey);
FolderRoot = FolderCurrent(1:FolderRootId(end)+numel(FolderKey)-1);
addpath(genpath(FolderRoot))

%% ----- 1) Inicializacao do drone ----------------------------------------
B = Bebop(1);
B.pPos.X(1:3) = [0; -5; 0.06];        % pousado na Base de Recarga
B.pPos.X(6)   = deg2rad(90);        % psi = 90°
B.pPos.Xo(1:3) = B.pPos.X(1:3);
B.rGetSensorData;
B.pPar.fightState = 'landed';

ts        = B.pPar.Ts;                % periodo de amostragem do drone
T_CONTROL = 1/30;                     % 30 Hz -> frequencia que o Bebop exige

%% ----- Opcoes de velocidade da simulacao --------------------------------
TEMPO_REAL = false;   % true  -> simula em tempo real (1 s de voo = 1 s de relogio)
                      % false -> roda o mais rapido que o MATLAB conseguir
PLOT_EVERY = 5;       % redesenha o drone a cada N passos de controle
                      % (aumente para acelerar; diminua para animacao mais fluida)

%% ----- 2) Parametros identificados do modelo (Bebop 2) ------------------
%  ddX_b = K_impar * U  -  K_par * dX_b      (por eixo: x, y, z, psi)
K1 = 0.8417;  K2 = 0.18227;   % eixo x
K3 = 0.8354;  K4 = 0.17095;   % eixo y
K5 = 3.966;   K6 = 4.001;     % eixo z
K7 = 9.8524;  K8 = 4.7295;    % eixo psi (guinada)

F1 = diag([K1 K3 K5 K7]);     % ganhos IMPARES  -> atuam no sinal de controle
F2 = diag([K2 K4 K6 K8]);     % ganhos PARES    -> atuam no arrasto/velocidade

%% ----- 3) Ganhos do controlador -----------------------------------------
Kp = diag([0.8  0.8  1.0  1.0]);   % proporcional (erro de POSICAO x,y,z,psi)
Kd = diag([1.0  1.0  1.5  1.0]);   % derivativo   (erro de VELOCIDADE)
%  Obs: ganho alto -> oscilacao/saturacao (o professor mostrou ao vivo).
%       O tanh() no erro de posicao ja limita o sinal antes de saturar.

%% ----- 4) OBSTACULOS: prateleiras da estufa -----------------------------
%   [ centro_x  centro_y  largura_x  largura_y ]  (blocos alinhados aos eixos)
Obst_ = [ -3.5  -2.0   3.0  2.4 ;
         -3.1   3.0   3.0  2.4 ;
          2.5   3.0   3.0  2.4 ;
          2.5  -2.0   3.0  2.4 ];
Halt = 2.0;                        % altura das prateleiras [m]


Obst = {
    -3.5, -2.0, 3.0, 2.4, 2.0, [0.50 0 0], "Prateleira A" ;
    -3.1,  3.0, 3.0, 2.4, 2.0, [0 0.50 0], "Prateleira B" ;
     2.5,  3.0, 3.0, 2.4, 2.0, [0 0 0.50], "Prateleira C" ;
     2.5, -2.0, 3.0, 2.4, 2.0, [0 0.50 0.50], "Prateleira D" ;
    };

%Baias
Baias = { 
    0.0, -5.0, deg2rad(90),  0.8, 'seta2.png',"Base"  , -0.20,  -0.35;
    %-3.0,  0.0, deg2rad(-90), 0.8, 'seta1.png',"Baia 1", -0.20 ,  0.35;
    %-5.0,  3.0, deg2rad(0),   0.8, 'seta1.png',"Baia 2", -0.20 ,  0.0 ;
    %4.5,  3.0, deg2rad(180), 0.8, 'seta1.png',"Baia 3", -1.00 ,  0.0 ;
    %2.5, -4.0, deg2rad(90),  0.8, 'seta1.png',"Baia 4", -0.20 , -0.35;
    };


%% ----- 5) MISSAO: lista de waypoints ------------------------------------
%   [ x   y   z   psi(graus)   ehBaia ]
%   ehBaia = 1 -> ponto de inspecao (camera apontada para a planta)
%   ehBaia = 0 -> ponto de passagem (corredor)
Wp = [  0.0  -5.0   1.0    90    0 ;   % hover na base apos decolar
        0.0   0.0   3.0    180   0 ;   % sobe pelo corredor central
       -1.0   0.5   3.0   -135    0 ;
       -3.0   0.0   3.0   -90    1 ;   % >>> BAIA A  (-3, 0, 3m, -90)
      % -3.5   0.5   3.0    90    0 ;   % recua
       -5.0   0.5   2.0    45    0 ;
       -5.7   2.0   2.0     0    0 ;
       -5.0   3.0   2.0     0    1 ;   % >>> BAIA B  (-5, 3, 2m, 0)
       -5.7   4.7   2.0     0    0 ;   % contorna por cima
       -1.0   5.0   2.0   -120    0 ;   % contorna por cima
        0.5   5.0   2.0   -60    0 ;   % contorna por cima    
        5.7   5.0   1.0   -120    0 ;   % atravessa a borda superior
        5.7   3.0   1.0    180    0 ;
        5.0   2.0   1.0    180    1 ;   % >>> BAIA C  (5, 2, 1m, 180)
        5.7   1.0   1.0   -135   0 ;
        5.7  -5.0   3.0    135    0 ;
        3.0  -5.0   3.0    90    1 ;   % >>> BAIA D  (3, -5, 3m, 90)
        0.0  -5.0   1.0    90    0 ;
        0.0  -5.0   0.0    90    1 ];  % >>> BASE DE RECARGA (0,-5,1m,90)




Wp_ = [  -5.0  0.0  1.0    90    0 ;   % hover na base apos decolar
         5.0  0.0  1.0    90    0 ;   % hover na base apos decolar
        -5.0  0.0  1.0    90    1 ;   % hover na base apos decolar
         5.0  0.0  1.0    90    0 ;   % hover na base apos decolar
        -5.0  0.0  1.0    90    1 ;   % hover na base apos decolar
         5.0  0.0  1.0    90    0 ;   % hover na base apos decolar
        -5.0  0.0  1.0    90    1 ;   % hover na base apos decolar
         5.0  0.0  1.0    90    0 ;   % hover na base apos decolar
        -5.0  0.0  1.0    90    1 ];   % hover na base apos decolar



Wp(:,4) = deg2rad(Wp(:,4));       % psi em radianos
ehBaia  = Wp(:,5);
nWp     = size(Wp,1);
rotBaia = {'A','B','C','D',''};

%% ----- 6) Tolerancias ---------------------------------------------------
tolBaia = 0.10;            % 10 cm  -> chegou na baia (inspecao)
tolVia  = 0.30;            % 30 cm  -pause(0.03)> passou pelo corredor (nao precisa parar)
tolPsi  = deg2rad(5);      % 5 graus -> camera alinhada (so nas baias)
pause(0.03)
%% ----- 7) Ambiente grafico ----------------------------------------------
janelaPosi = [500 100 1280 850];

limites = [-7 7 -7 7 0 4];
f1 = figure('Name','Inspecao em Estufa - Bebop 2','NumberTitle','off');
   
f1.Position = janelaPosi;      % janela maior (x, y, largura, altura)
figure(f1);
Ground = patch(limites([1 1 2 2]),limites([3 4 4 3]),[0 0 0 0],[0.6 1 0.6]);
Ground.FaceAlpha = 0.3;
view(-35,30), axis equal, axis(limites), grid on
lighting phong; material shiny; lightangle(-45,30)
%ax1 = axes('Parent', f1);

desenhaBaias(Baias{1,:});

% ATENCAO: mCADplot deve vir ANTES dos demais objetos (na 1a chamada ele
% reinicializa o eixo e apagaria tudo que fosse desenhado antes dele).
B.mCADplot;
B.mCADcolor([.80 .21 .21]);
B.mCADplot;

hold on
xlabel('x [m]'), ylabel('y [m]'), zlabel('z [m]')

% Prateleiras (obstaculos)
%for k = 1:size(Obst,1)
%    desenhaPrateleira(Obst(k,1),Obst(k,2),Obst(k,3),Obst(k,4),Halt);
%end

for k = 1:size(Obst,1)
    desenhaPrateleira(Obst{k,:});
end

% Base de recarga e baias
%plot3(0,-5,0,'s','MarkerSize',12,'MarkerFaceColor',[0.2 0.6 1],'MarkerEdgeColor','k');
%text(0,-5,0.3,'Base','FontWeight','bold');
kb = 0;
for k = 1:nWp
    if ehBaia(k)
        kb = kb + 1;
        plot3(Wp(k,1),Wp(k,2),Wp(k,3),'r.','MarkerSize',22);
        text(Wp(k,1)+0.2,Wp(k,2)+0.2,Wp(k,3)+0.2, ...
             sprintf('%s: %d^o',rotBaia{kb},round(rad2deg(Wp(k,4)))), ...
             'Color','r','FontWeight','bold','FontSize',9);
    end
end


plot3(Wp(:,1),Wp(:,2),Wp(:,3),':','Color',[.4 .4 .4]);            % rota planejada
hTraj = plot3(B.pPos.X(1),B.pPos.X(2),B.pPos.X(3),'b-','LineWidth',1.5);
hAlvo = plot3(Wp(1,1),Wp(1,2),Wp(1,3),'gp','MarkerSize',14,'MarkerFaceColor','g');
traj  = B.pPos.X(1:3)';        % trajetoria guardada em array
rotate3d on                    % permite girar a cena com o mouse durante o voo
drawnow

%% ----- 8) Armazenamento -------------------------------------------------
t_max   = 240;                                   % tempo maximo [s]
simData = zeros(ceil(t_max/T_CONTROL)+10, 29);   % 1 linha por passo de controle
%  1:12 -> Xd | 13:24 -> X | 25:28 -> U (ux,uy,uz,upsi) | 29 -> tempo
j = 1;

%% ----- 9) Laco de controle ----------------------------------------------
idx = 1;  missaoCompleta = false;  decolou = false;
passo = 0;                 % contador de passos (para o plot)
t_atual = 0;               % relogio VIRTUAL da simulacao [s]

t = tic;  t_control = tic;
fprintf('\nIniciando missao de inspecao...\n');

pause(3)

while t_atual < t_max && ~missaoCompleta

    % --- Janela de execucao ----------------------------------------------
    if TEMPO_REAL
        if toc(t_control) < T_CONTROL   % espera o relogio real
            continue
        end
        t_control = tic;
    end
    % Passo fixo: o relogio da simulacao anda T_CONTROL a cada iteracao
    t_atual = t_atual + T_CONTROL;
    passo   = passo + 1;

    % --- Decolagem (primeiros 0.5 s) -------------------------------------
    if ~decolou && t_atual > 0.5
        B.pPar.fightState = 'taking-off';
        decolou = true;
    end

    % --- Pose desejada = waypoint atual -----------------------------------
    B.pPos.Xd(:)     = 0;
    B.pPos.Xd([1 2 3 6]) = Wp(idx,1:4)';   % alvo fixo -> velocidades = 0

    % --- Leitura de sensores e erro ---------------------------------------
    B.rGetSensorData;
    


    B.pPos.Xtil = B.pPos.Xd - B.pPos.X;
    B.pPos.Xtil(6) = atan2(sin(B.pPos.Xtil(6)),cos(B.pPos.Xtil(6))); % wrap psi

    % --- CONTROLADOR DINAMICO INVERSO -------------------------------------
    psi = B.pPos.X(6);
    R = [cos(psi) -sin(psi) 0 0 ;
         sin(psi)  cos(psi) 0 0 ;
            0         0     1 0 ;
            0         0     0 1];

    Xtil  = B.pPos.Xtil([1 2 3 6]);    % erro de posicao   (x,y,z,psi)
    dXtil = B.pPos.Xtil([7 8 9 12]);   % erro de velocidade
    dX    = B.pPos.X([7 8 9 12]);      % velocidade atual

    eta = Kd*dXtil + Kp*tanh(Xtil);    % tanh satura o erro (evita comando abrupto)
    U   = (R*F1) \ ( eta + R*F2*dX );  % lei de controle

    U = min(max(U,-1),1);              % comandos do Bebop em [-1, 1]
    B.pSC.Ud([1 2 3 6]) = U;
    B.rSendControlSignals;

    % --- Troca de waypoint -------------------------------------------------
    rho = norm(B.pPos.Xtil(1:3));               % erro de posicao 3D
    if ehBaia(idx)
        chegou = (rho < tolBaia) && (abs(B.pPos.Xtil(6)) < tolPsi);
    else
        chegou = (rho < tolVia);                % corredor: nao checa psi
    end
    if chegou
        if idx < nWp
            idx = idx + 1;
        else
            missaoCompleta = true;
        end
    end

    % --- Armazenamento (todo passo) ---------------------------------------
    simData(j,:) = [B.pPos.Xd'  B.pPos.X' U'  t_atual ];   % U = comando calculado
    j = j + 1;

    % --- Grafico (so a cada PLOT_EVERY passos) -----------------------------
    traj(end+1,:) = B.pPos.X(1:3)';   %#ok<SAGROW>
    if mod(passo,PLOT_EVERY) == 0 || missaoCompleta
        B.mCADplot;                   % redesenha o CAD do drone
        hTraj.XData = traj(:,1); hTraj.YData = traj(:,2); hTraj.ZData = traj(:,3);
        hAlvo.XData = Wp(idx,1); hAlvo.YData = Wp(idx,2); hAlvo.ZData = Wp(idx,3);
        title(sprintf('wp %d/%d | erro = %.2f m | t = %.1f s',idx,nWp,rho,t_atual));
        drawnow                       % processa mouse -> permite girar a cena
        pause(0.1)
    end
end
fprintf('Tempo de processamento: %.1f s (voo simulado: %.1f s)\n', toc(t), t_atual);

%% ----- 10) Pouso --------------------------------------------------------
B.pPar.fightState = 'landing';
B.pSC.Ud(:) = 0;
B.rSendControlSignals;
simData(j:end,:) = [];
if missaoCompleta
    fprintf('Missao concluida em %.1f s de voo.\n', t_atual);
else
    fprintf('Tempo maximo atingido no waypoint %d/%d.\n', idx, nWp);
end

pause(1)

%% ========================================================================
%  REPRODUCAO DA VISAO DA CAMERA DO DRONE
% ========================================================================

tempoCam = simData(:,29);
xCam     = simData(:,13);
yCam     = simData(:,14);
zCam     = simData(:,15);
psiCam   = simData(:,18);

% Janela da camera
fCam = figure( ...
    'Name','Visao da camera do drone', ...
    'NumberTitle','off', ...
    'Position',janelaPosi);

axCam = axes('Parent',fCam);

hold(axCam,'on');
grid(axCam,'on');

axis(axCam,limites);
axis(axCam,'equal');

xlabel(axCam,'x [m]');
ylabel(axCam,'y [m]');
zlabel(axCam,'z [m]');

% ----------------------------------------------------------
% Piso
% ----------------------------------------------------------
patch(axCam, ...
    limites([1 1 2 2]), ...
    limites([3 4 4 3]), ...
    [0 0 0 0], ...
    [0.6 1 0.6], ...
    'FaceAlpha',0.3, ...
    'EdgeColor','none');

% ----------------------------------------------------------
% Prateleiras
% ----------------------------------------------------------
for k = 1:size(Obst,1)
    desenhaPrateleiraCamera( axCam, Obst{k,:});
end

desenhaBaiasCamera(axCam, Baias{1,:});

% Rota apenas para facilitar os primeiros testes
plot3(axCam,Wp(:,1),Wp(:,2),Wp(:,3),':k');

% Campo de visao da camera
camva(axCam,70);
camproj(axCam,'perspective');

% Quantas amostras serão puladas na reprodução
PASSO_CAMERA = 3;

% Fator de velocidade:
% 1.0 = tempo real
% 0.5 = duas vezes mais rapido
% 2.0 = duas vezes mais lento
FATOR_TEMPO = 0.5;

for k = 1:PASSO_CAMERA:length(tempoCam)

    if ~isvalid(fCam)
        break
    end

    % Posição registrada do drone
    posicao = [xCam(k), yCam(k), zCam(k)];

    % Direção horizontal determinada pelo psi
    direcao = [cos(psiCam(k)), ...
               sin(psiCam(k)), ...
               0];

    % A câmera olha alguns metros à frente
    distanciaAlvo = 3;

    alvo = posicao + distanciaAlvo*direcao;

    % Pequena inclinação para baixo
    alvo(3) = alvo(3) - 0.35;

    % Posiciona e orienta a câmera
    campos(axCam,posicao);
    camtarget(axCam,alvo);
    camup(axCam,[0 0 1]);

    title(axCam,sprintf( ...
        'Camera do drone | t = %.1f s | \\psi = %.1f^o', ...
        tempoCam(k),rad2deg(psiCam(k))));

    drawnow;

    % Mantém aproximadamente a escala temporal gravada
    if k + PASSO_CAMERA <= length(tempoCam)

        dt = tempoCam(k + PASSO_CAMERA) - tempoCam(k);

        pause(max(0,FATOR_TEMPO*dt));
    end
end

pause(5)

%% ========================================================================
%  11) ANALISE GRAFICA
% ========================================================================
tempo = simData(:,29);

figure('Name','Posicao')

subplot(4,1,1), plot(tempo,simData(:,1),'r--',tempo,simData(:,13),'b'), grid
title('Posição em X ')
legend({'$x_d$','$x$'},'Interpreter','latex'), ylabel('x [m]')

subplot(4,1,2), plot(tempo,simData(:,2),'r--',tempo,simData(:,14),'b'), grid
title('Posição em Y ')
legend({'$y_d$','$y$'},'Interpreter','latex'), ylabel('y [m]')

subplot(4,1,3), plot(tempo,simData(:,3),'r--',tempo,simData(:,15),'b'), grid
title('Posição em Z ')
legend({'$z_d$','$z$'},'Interpreter','latex'), ylabel('z [m]'), xlabel('tempo [s]')

subplot(4,1,4),plot(tempo,rad2deg(simData(:,6)),'r--',tempo,rad2deg(simData(:,18)),'b'), grid
title('Orientacao da camera (guinada) ')
legend({'$\psi_d$','$\psi$'},'Interpreter','latex')

xlabel('tempo [s]'), ylabel('\psi [graus]'), title('Orientacao da camera')

figure('Name','Sinais de controle')
subplot(4,1,1), plot(tempo,simData(:,25)), grid, ylabel('u_x'), ylim([-1.1 1.1])
title('Controle de arfagem (Pitch) gera propulsão em x do drone')
subplot(4,1,2), plot(tempo,simData(:,26)), grid, ylabel('u_y'), ylim([-1.1 1.1])
title('Controle de rolagem (Roll) gera propulsão em y do drone')
subplot(4,1,3), plot(tempo,simData(:,27)), grid, ylabel('u_z'), ylim([-1.1 1.1])
title('Propulsão vertical')
subplot(4,1,4), plot(tempo,simData(:,28)), grid, ylabel('u_\psi'), ylim([-1.1 1.1])
title('Controle de guinada (Yaw) direciona a frente do drone com a câmera ')
xlabel('tempo [s]')

figure('Name','Erro de posicao')
erroPos = sqrt(sum((simData(:,1:3)-simData(:,13:15)).^2,2));
plot(tempo,erroPos,'k','LineWidth',1.3), grid
xlabel('tempo [s]'), ylabel('\rho [m]'), title('Erro de posicao 3D')

%% ========================================================================
function desenhaPrateleira_(cx, cy, sx, sy, H)
% Prateleira da estufa: bloco 3D alinhado aos eixos
    x0=cx-sx/2; x1=cx+sx/2; y0=cy-sy/2; y1=cy+sy/2;
    v = [x0 y0 0; x1 y0 0; x1 y1 0; x0 y1 0; ...
         x0 y0 H; x1 y0 H; x1 y1 H; x0 y1 H];
    f = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
    patch('Vertices',v,'Faces',f,'FaceColor',[0.35 0.35 0.35], ...
          'FaceAlpha',0.55,'EdgeColor',[0.2 0.2 0.2]);
end

function h = desenhaPrateleira(cx, cy, sx, sy, H, cor, rotulo)
% Desenha um obstaculo como bloco 3D alinhado aos eixos, centrado em (cx,cy)
    x0=cx-sx/2; x1=cx+sx/2; y0=cy-sy/2; y1=cy+sy/2;
    v = [x0 y0 0; x1 y0 0; x1 y1 0; x0 y1 0; ...
        x0 y0 H; x1 y0 H; x1 y1 H; x0 y1 H];
    faces = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
    h = patch('Vertices',v,'Faces',faces,'FaceColor',cor,'FaceAlpha',1.0,'EdgeColor',[0.45 0.45 0.45]);
    if nargin >= 7 && ~isempty(rotulo)
        text(cx, cy, H+0.15, rotulo, 'HorizontalAlignment','center', 'FontWeight','bold','Color','w');
    end
end

function desenhaPrateleiraCamera(ax,cx,cy,sx,sy,H,cor, rotulo)
% Desenha uma prateleira no eixo da camera

x0 = cx-sx/2;
x1 = cx+sx/2;

y0 = cy-sy/2;
y1 = cy+sy/2;

v = [x0 y0 0;
    x1 y0 0;
    x1 y1 0;
    x0 y1 0;
    x0 y0 H;
    x1 y0 H;
    x1 y1 H;
    x0 y1 H];

f = [1 2 3 4;
    5 6 7 8;
    1 2 6 5;
    2 3 7 6;
    3 4 8 7;
    4 1 5 8];

patch(ax, ...
    'Vertices',v, ...
    'Faces',f, ...
    'FaceColor',cor, ...
    'FaceAlpha',0.75, ...
    'EdgeColor',[0.15 0.15 0.15]);

if nargin >= 7 && ~isempty(rotulo)
    text(cx, cy, H+0.15, rotulo, 'HorizontalAlignment','center', 'FontWeight','bold','Color','w');
end

end


function h = desenhaBaias(x, y, theta, L, arquivo, nome, xt, yt)

% Carrega a imagem
[img, ~, alpha] = imread(arquivo);

% Grupo de transformação
hg = hgtransform;

% Desenha a imagem centrada na origem
h.imagem = image( [-L/2 L/2], [-L/2 L/2], img, 'Parent', hg);

if ~isempty(alpha)
    set(h.imagem, 'AlphaData', alpha);
end

% Nome colocado na base da seta
% A seta original deve apontar para +X
h.nome = text(-L/2 + xt,yt, nome,'Parent',hg,'HorizontalAlignment', ...
    'right','VerticalAlignment','middle','FontWeight','bold','Color','k');

% Rotação e translação do conjunto
T = makehgtform('translate', [x y 0.01]) * makehgtform('zrotate', theta);
set(hg, 'Matrix', T);
h.grupo = hg;
axis xy;
end

function h = desenhaBaiasCamera(ax, x, y, theta, L, arquivo, nome, xt, yt)

% Grupo de transformação pertencente ao eixo escolhido
hg = hgtransform('Parent', ax);

% Carrega a imagem
[img, ~, alpha] = imread(arquivo);

% Desenha a imagem centrada na origem
h.imagem = image( ...
    [-L/2 L/2], ...
    [-L/2 L/2], ...
    img, ...
    'Parent', hg);

if ~isempty(alpha)
    set(h.imagem, 'AlphaData', alpha);
end

% Nome colocado na base da seta
h.nome = text( ...
    -L/2 + xt, ...
    yt, ...
    nome, ...
    'Parent', hg, ...
    'HorizontalAlignment', 'right', ...
    'VerticalAlignment', 'middle', ...
    'FontWeight', 'bold', ...
    'Color', 'k');

% Rotação e translação
T = makehgtform('translate', [x y 0.01]) * ...
    makehgtform('zrotate', theta);

set(hg, 'Matrix', T);

h.grupo = hg;

axis(ax, 'xy');
end