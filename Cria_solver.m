function [solver, args] = Cria_solver(MyMPC,MySolverOptions,fcao_h)

    % Marcador de tempo do solver com importação da biblioteca CasADi
    tInicializa = tic;
    import casadi.*;

    % Assumindo que só vai passar por aqui uma vez, resgatamos nomes dos parâmetros
    % para favorecer digitação e um melhor entendimento das linhas de código seguintes
    
    % Resgata parâmetros da planta
    Ts = MyMPC.Ts;
    Xmin  = MyMPC.Restricoes.Xmin;    % Limite minimo para os estados X
    Xmax  = MyMPC.Restricoes.Xmax;    % Limite máximo para os estados X
    Umin  = MyMPC.Restricoes.Umin;    % Limite minimo para as entradas U
    Umax  = MyMPC.Restricoes.Umax;    % Limite máximo para as entradas U
    dUmax = MyMPC.Restricoes.dUmax;   % Limite minimo para as variações nas entradas U
    Ymax = fcao_h(Xmax);              % Limite máximo para as saidas Y

    % Resgata parâmetros do MPC
    nx = MyMPC.Modelo.nx;     nu = MyMPC.Modelo.nu;     ny = MyMPC.Modelo.ny;
    Qy = MyMPC.Sintonia.Qy;   Qu = MyMPC.Sintonia.Qu;   R = MyMPC.Sintonia.R;
    Hp = MyMPC.Sintonia.Hp;   Hc = MyMPC.Sintonia.Hc;
    ModeloPreditor = MyMPC.Modelo.ModeloPreditor;
  
    %% ===================================================
    %% Variáveis simbolicas para o problema de otimização
    % Para melhor entendimento, as COLUNAS representarão a evolução do instantes k das variáveis de decisão
    X = SX.sym('X',nx,1+Hp);    % Estado atual + Estados futuros de 1 até Hp
    U = SX.sym('U',nu,Hp);      % Ações de controle com dimensão do horizonte Hp (mas as ações serão consideradas apenas até Hc)
    % DU = SX.sym('DU',nu,Hp);    % Variações nas ações de controle sobre o horizonte Hp, mas para função custo usaremos até Hc

    %% ===================================================
    %% Parâmetros dinâmicos que são oferecidos como argumentos para o Solver (durante a simulação) 
    % (ARGS.P definidos no bloco MPC antes desta chamada para criar a rotina do SOLVER)
    Indice = [nx ...  % Dim X     = Medições
              nu ...  % Dim U     = Ações
              ny ...  % Dim Ysp   = Saida desejada
              ny ];   % Dim ErroY = Erro na saida

    % Cria vetor de parâmetros na dimensão especificada
    Params = SX.sym('P',sum(Indice));
    
    % Associa variáveis simbólicas com as respectivas partes no vetor de
    % parâmetros vindos de ARGS.P
    ArgsParam = ExtraiParametros(Params,Indice,{'Xk0', 'Uk0', 'Ysp', 'ErroY'});
    Xk0   = ArgsParam.Xk0;    % Valores dos estados (medições) na entrada do bloco MPC
    Uk0   = ArgsParam.Uk0;    % Ação de controle atual
    Ysp   = ArgsParam.Ysp;    % Valores de saida desejados (setpoints)
    ErroY = ArgsParam.ErroY;  % Erro entre a saida desejada e a última medição

    %% ===================================================================================
    % MONTAGEM DAS RESTRIÇÕES (atuais e futuras) DAS VARIÁVEIS DE DECISÃO (lbx/ubx)
    % Vale lembrar que no modo MultipeShooting, estas variáveis de decisão envolvem X e U

    args = struct;  % Inicializa variável que vai armazenar a estrutura de argumentos do NLP
    args.lbx = [];  % Inicializa limites inferiores para as restrições dos estados do MPC (x0 até Hp+1, u0 até Hp)
    args.ubx = [];  % Inicializa limites superiores para as restrições dos estados do MPC

    % Observe que os estados X (medições) podem ter restrições dinâmicas, mas lbx/ubx
    % não podem conter fórmulas
    % Para limitar o espaço de busca do solver, estes limites podem vir por parâmetros externos
    % As restrições especificas devem ser tratadas em g

    % Para os estados atuais e para todo o horizonte Hp (dimensão 1+Hp)
    for k=1:1+Hp % Do instante 1 (atual), até o final do horizonte predito
        args.lbx=[args.lbx, Xmin];   % Limites inferiores para os estados X 
        args.ubx=[args.ubx, Xmax];   % Limites superiores para os estados X
    end

    % Para as ações de controle em todo o horizonte futuro, fazemos até Hp pois o U precisará ser calculado até
    % o horizonte final. Na ponderação da função custo, porém, entra apenas até Hc
    for k=1:Hp
        args.lbx=[args.lbx, Umin]; % Limites inferiores para a ação de controle U
        args.ubx=[args.ubx, Umax]; % Limites superiores para a ação de controle U
    end

    % ====================================================
    %% Montando as restrições de igualdade/desigualdade em g
    % Inicializa variável para guardar as fórmulas das restrições que vamos criar livremente
    g=[];            % Inicializa variáveis
    args.lbg=[];     % Inicializa limites inferiores para as restrições que vamos criar "livremente"
    args.ubg=[];     % Inicializa limites superiores para as restrições que vamos criar "livremente"

    % OBSERVAR QUE AS RESTRIÇÕES SERÃO EMPILHADAS EM COLUNAS ENQUANTO SEUS
    % ARGUMENTOS (lbx/ubx, lbg/ubg) SERÃO MONTADOS EM LINHA
    
    % ====================================================
    %% Restrições de igualdade para assegurar que os estados futuros vão seguir as predições
    % Multipleshooting = restrições de igualdade para seguir dinâmica prevista para o sistema
    
    % Define o X(1) como sendo as medições obtidas na entrada da planta
    Diferenca = X(:,1) - Xk0;          % Diferença entre o estados X atual e as medições atuais 
    g = [g; Diferenca];                % Impor restrição de igualdade para impor dinâmica futura
    args.lbg=[args.lbg, zeros(1,nx)];  % Limite inferior = 0 para a Diferenca
    args.ubg=[args.ubg, zeros(1,nx) ]; % Limite superior = 0 para a Diferenca

    % Insere restrições de igualdade para forçar dinâmica futura igual as predições (MultipleShooting)
    for k=1:Hp
        % Estima passo futuro com base nos estados atuais e ações de controle atuais
         x_predito = UpdateModelo(Ts,X(:,k),U(:,k),ModeloPreditor,MyMPC.Modelo.MetodoIntegracao);

        % Restrições de igualdade para impor a dinâmica futura (técnica multipleshooting)
        Diferenca = X(:,k+1) - x_predito;    % Diferença entre os estados X futuros e os valores preditos
        g = [g ; Diferenca];                 % Impor restrição de igualdade para impor dinâmica futura
        args.lbg = [args.lbg, zeros(1,nx) ]; % Limite inferior = 0 para a Diferenca
        args.ubg = [args.ubg, zeros(1,nx) ]; % Limite superior = 0 para a Diferenca
    end
    
    % ====================================================
    %% Restrições para o Delta U
    % Limita a primeira ação de controle pelo máximo DeltaU, tendo como referência a ação de controle atualmente aplicada
    Delta =  U(:,1) - Uk0;  % Garante que o primeiro DeltaU vai ter como referência a entrada atual
    g = [g; Delta];         % Insere restrição em g 
    args.lbg=[args.lbg,-dUmax ]; % Limite inferior para Delta
    args.ubg=[args.ubg, dUmax ]; % Limite superior para Delta

    % Restrições para definir limites de variações nas entradas (DeltaU)
    % até o horizonte de controle definido como Hc
    for k = 2:Hc
        % Cálculo da variação na ação de controle = DeltaU
        Delta = U(:,k) - U(:,k-1);  % Variação na ação de controle 
        g = [g ; Delta];            % Restrição para a variação
        args.lbg=[args.lbg,-dUmax]; % Limite inferior para Delta = -dUmax
        args.ubg=[args.ubg, dUmax]; % Limite superior para Delta =  dUmax
    end    

    % ====================================================
    %% Restrições para as ações de controle depois do Hc
    % Depois do instante Hc, seguir a teoria e manter a mesma ação de controle futura
    % que seja posterior ao Hc
    for k = Hc+1:Hp
        Delta = U(:,k) - U(:,k-1);  % Restrição de igualdade vai assegurar ação U igual a anterior
        g = [g; Delta];             
        args.lbg=[args.lbg, zeros(1,nu)];  % Limite mínimo para a variação
        args.ubg=[args.ubg, zeros(1,nu)];  % Limite máximo para a variação
    end

    % ====================================================
    %% Preparando o custo da função objetivo
    % Lembrar que X(:,1) são as medidas atuais. Da coluna 2 em diante teremos os estados futuros estimados de 1 até Hp
    fob = 0;     % Inicializa custo da função objetivo

    for k=1:Hp   % Para todo o horizonte de predição Hp
        % Incrementa custo com a diferença entre as saidas estimadas e o setpoint desejado
        % Observar que o ErroY entra para zerar offset provocado pelo erro do estimador
        y_saida = fcao_h(X(:,k+1));  % Saida estimada (variáveis controladas por setpoint - retorna coluna) 
        y_custo = (y_saida-Ysp+ErroY)./Ymax(:);  % Normaliza
        fob = fob + y_custo' * Qy * y_custo;
    end

    for k=1:Hc   % Para todo o horizonte de controle Hc
        % Incrementa custo com a ação de controle U
        u_custo = U(:,k)./Umax(:);  % Normaliza
        fob = fob + u_custo' * Qu * u_custo;
    end

    for k=2:Hc   % Para todo o horizonte de controle Hc
        % Incrementa custo com o valor de DeltaU
        Delta = U(:,k) - U(:,k-1);  % Variação nas entradas
        Delta = Delta./Umax(:);     % Normaliza
        fob = fob + Delta' * R * Delta;
    end
    % ======================================================================================
    %% ========================Configuração do otimizador====================================
    % Monta as variáveis de decisão em um vetor coluna - esta dimensão é fundamental para entender as contas e indexações
    % Saida do Solver. Dimensão = [ EstadosAtuais + EstadosFuturos em todo HP  +    U    ]
    %                  Dimensão = [                  nx*(1+Hp)                     nu*Hp ]
    opt_variables=[X(:); U(:)];
    
    % Define a estrutura para problema de otimização não linear (NLP, Nonlinear Programming)
    nlp = struct('f',fob,'x',opt_variables,'g', g, 'p', Params);
    
    solver = nlpsol('solver','ipopt', nlp, MySolverOptions); % Define o Interior Point OPTimizer (ipopt) para resolver o problema de otimização não linear (nlp)
    
    % Dispoiniliza na tela o tempo gasto para iniclizar o Solver
    t_inicializacao = toc(tInicializa);                      % Tempo gasto para a inicialização do Solver
    disp(strcat("Tempo para criação do Solver = ",num2str(t_inicializacao),"s"))
end
%% ==========================================================================================
%  =============================  FIM DO PROGRAMA PRINCIPAL  ================================
%% ==========================================================================================