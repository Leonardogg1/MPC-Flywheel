function [ModeloDinamico, n_states, n_controls] = DefineModelo(m,e,Id,Ip,K,C,L,Kf,s0)
    % Define modelo dinâmico na forma simbólica
% O sistema dinâmico é definido pelas equações diferenciais do processo
% No caso do rotor sobre dois mancais, recebe como parâmetros:
% m  : massa do rotor
% e  : erro de excentricidade
% Id : momento de inércia diametral
% Ip : momento de inércia polar
% K  : rigidez passiva do mancal
% C  : amortecimento passivo do mancal
% L  : distância do centro de massa aos mancais
% Kf : constante de força do mancal ativo
% s0 : entreferro nominal do mancal ativo
%
% ESTE ARQUIVO ESPELHA O SUBSISTEMA "Modelo Equacoes Diferenciais" DO FessMA.
% Qualquer alteração aqui precisa ter contrapartida lá, e vice-versa
    %% ==============================
% Importa a biblioteca para definição de expressões matemáticas simbólicas no Casadi
    import casadi.*
    %% ====================================================================
% ESTADOS DO PROCESSO
    X1_sym  = SX.sym('X1_sym');   % Posição do rotor no mancal 1, plano x
    X2_sym  = SX.sym('X2_sym');   % Posição do rotor no mancal 2, plano x
    Y1_sym  = SX.sym('Y1_sym');   % Posição do rotor no mancal 1, plano y
    Y2_sym  = SX.sym('Y2_sym');   % Posição do rotor no mancal 2, plano y
    Vx1_sym = SX.sym('Vx1_sym');  % Velocidade do rotor no mancal 1, plano x
    Vx2_sym = SX.sym('Vx2_sym');  % Velocidade do rotor no mancal 2, plano x
    Vy1_sym = SX.sym('Vy1_sym');  % Velocidade do rotor no mancal 1, plano y
    Vy2_sym = SX.sym('Vy2_sym');  % Velocidade do rotor no mancal 2, plano y
    Ga_sym  = SX.sym('Ga_sym');   % Fase acumulada do rotor, integral da rotação
% Monta vetor de estados do processo
    states = [X1_sym; X2_sym; Y1_sym; Y2_sym; ...
              Vx1_sym; Vx2_sym; Vy1_sym; Vy2_sym; Ga_sym];  % Variável para guardar estados do processo
    n_states = length(states); % Variável para guardar o número de estados do processo
    %% ====================================================================
% ENTRADAS E FORMULAÇÕES DO PROCESSO
    Om_sym  = SX.sym('Om_sym');   % Velocidade de rotação do rotor
    iX1_sym = SX.sym('iX1_sym');  % Corrente de controle do mancal 1, plano x
    iX2_sym = SX.sym('iX2_sym');  % Corrente de controle do mancal 2, plano x
    iY1_sym = SX.sym('iY1_sym');  % Corrente de controle do mancal 1, plano y
    iY2_sym = SX.sym('iY2_sym');  % Corrente de controle do mancal 2, plano y
% Variável para guardar as possíveis ações de controle (U)
    controls = [Om_sym; iX1_sym; iX2_sym; iY1_sym; iY2_sym];
% Variável para guardar o número de possíveis ações de controle (U)
    n_controls = length(controls);
    %% ====================================================================
% VARIÁVEIS AUXILIARES
    N1_sym = 1/m + L^2/Id;      % Termo próprio da inversa da matriz de massa
    N2_sym = 1/m - L^2/Id;      % Termo cruzado da inversa da matriz de massa
    ga_sym = Om_sym*Ip/(2*Id);  % Coeficiente giroscópico, proporcional à rotação
% Saturação do entreferro, igual aos blocos Sat_X1 .. Sat_Y2 do diagrama.
% Impede divisão por zero se o rotor alcançar o batente
    qlim = 0.9*s0;
    X1s_sym = fmin(fmax(X1_sym,-qlim),qlim);
    X2s_sym = fmin(fmax(X2_sym,-qlim),qlim);
    Y1s_sym = fmin(fmax(Y1_sym,-qlim),qlim);
    Y2s_sym = fmin(fmax(Y2_sym,-qlim),qlim);
% A corrente com sinal escolhe qual das duas bobinas do eixo é energizada,
% igual aos blocos Satp_ / Neg_ / Satn_ do diagrama. Corrente positiva puxa
% no sentido +q, negativa no sentido -q, e em i = 0 ambas ficam desligadas
    FaX1_sym = Kf*(fmax(iX1_sym,0)^2/(s0 - X1s_sym)^2 - fmax(-iX1_sym,0)^2/(s0 + X1s_sym)^2);
    FaX2_sym = Kf*(fmax(iX2_sym,0)^2/(s0 - X2s_sym)^2 - fmax(-iX2_sym,0)^2/(s0 + X2s_sym)^2);
    FaY1_sym = Kf*(fmax(iY1_sym,0)^2/(s0 - Y1s_sym)^2 - fmax(-iY1_sym,0)^2/(s0 + Y1s_sym)^2);
    FaY2_sym = Kf*(fmax(iY2_sym,0)^2/(s0 - Y2s_sym)^2 - fmax(-iY2_sym,0)^2/(s0 + Y2s_sym)^2);
% Força resultante em cada plano de mancal, passiva mais ativa
    F1X_sym = -K*X1_sym - C*Vx1_sym + FaX1_sym;
    F2X_sym = -K*X2_sym - C*Vx2_sym + FaX2_sym;
    F1Y_sym = -K*Y1_sym - C*Vy1_sym + FaY1_sym;
    F2Y_sym = -K*Y2_sym - C*Vy2_sym + FaY2_sym;
% Diferenças de velocidade que alimentam o acoplamento giroscópico
    Dvx_sym = Vx1_sym - Vx2_sym;
    Dvy_sym = Vy1_sym - Vy2_sym;
% Aceleração de desbalanceamento. A excentricidade é estática, então não gera
% momento e atua igualmente nos dois mancais de cada plano. Usa a fase
% acumulada, não Om*t, para ficar correta também em varredura de rotação
    Wx_sym = e*Om_sym^2*cos(Ga_sym);
    Wy_sym = e*Om_sym^2*sin(Ga_sym);
    %% ====================================================================
% EQUAÇÕES DO PROCESSO
% Equacoes que definem a dinâmica do sistema (resgatar ModeloDinamicoResumo.DOC)
    Equacoes = [Vx1_sym; ...                                                    % dX1/dt
                Vx2_sym; ...                                                    % dX2/dt
                Vy1_sym; ...                                                    % dY1/dt
                Vy2_sym; ...                                                    % dY2/dt
                N1_sym*F1X_sym + N2_sym*F2X_sym - ga_sym*Dvy_sym + Wx_sym; ...  % dVx1/dt
                N2_sym*F1X_sym + N1_sym*F2X_sym + ga_sym*Dvy_sym + Wx_sym; ...  % dVx2/dt
                N1_sym*F1Y_sym + N2_sym*F2Y_sym + ga_sym*Dvx_sym + Wy_sym; ...  % dVy1/dt
                N2_sym*F1Y_sym + N1_sym*F2Y_sym - ga_sym*Dvx_sym + Wy_sym; ...  % dVy2/dt
                Om_sym];                                                        % dGamma/dt
% Função não linear f(x,u), fornece o estado futuro a partir das entradas e estados atuais
    ModeloDinamico=Function('ModeloDinamico',{states controls},{Equacoes});
end