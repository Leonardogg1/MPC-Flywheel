%%  IMPLEMENTAÇÃO MPC USANDO O CASADI
classdef block_MPC < matlab.System
    %================================================================
    properties (DiscreteState)      % Não usamos
    end
    %================================================================
    % PROPRIEDADES PRIVADAS (Estado e cache de variáveis para usar no StepImpl)
    properties (Access = private)   % Criação das variáveis que vão compor o OBJETO
        
        casadi_solver     % Variável que armazenará a estrutura do Solver para o OCP

        Planta            % Parâmetros gerais da planta à ser controlada
        MyMPC             % Parâmetros gerais do MPC
        MySolverOptions   % Parâmetros gerais de configuração do solver IPOPT
        
        fcao_h            % Para proceder a conta y=h(x) e obter as saidas em função da matriz h definida
        Predicao          % Para guardar a predição no instante anterior
       
        % Restrições configuradas para o Solver
        lbx               % Lower Bounds para os Estados do MPC (X e U)
        ubx               % Upper Bounds para os Estados do MPC (X e U)
        lbg               % Lower Bounds para as restrições [g] que forem criadas
        ubg               % Upper Bounds para as restrições [g] que forem criadas   

        % Condições iniciais para o Solver
        x0                % Para guardar condições iniciais dos estados (X) atuais e em todo horizonte Hp futuro
        u0                % Para guardar condições iniciais das ações de controle (U) em todo o horizonte futuro

        % Parâmetro de Debug
        Debug             % (1/0) Flag para permitir/inibir mensagens de Debug
    end
    %%======================================================
    methods (Access = protected)
        %% ==================================================================
        % MÉTODOS ESTÉTICOS
        % ===================================================================
        % ENTRADAS DO BLOCO
        % Nomes das variáveis de entrada para compor o bloco
        function [n1,n2,n3] = getInputNamesImpl(~)
            n1 = 'Estados (X)';
            n2 = 'Y desejado (Yset)';
            n3 = 'Rotacao medida (Om)';
        end
        %=============================
        function Dim = getNumInputsImpl(~)  % Número de pinos de entradas do bloco MPC
            Dim = 3;   % [X, Yset, Om]
        end
        %=============================
        function [Dim_X, Dim_Y, Dim_Om] = getInputSizeImpl(~)  % Dimensão dos pinos de entrada
            MPC = evalin('base','MyMPC');   % Variável temporária
            Dim_X = MPC.Modelo.nx;    % Dimensão dos estados X do processo
            Dim_Y = MPC.Modelo.ny;    % Dimensão das saidas Y do processo
            Dim_Om = 1;               % Rotação medida, escalar
        end
        %=============================
        function [dt1,dt2,dt3] = getInputDataTypeImpl(~)   % Tipo das variáveis de entrada - usamos todas "double"
            [dt1,dt2,dt3] = deal('double');
        end
        %=============================
        function [cp1,cp2,cp3] = isInputComplexImpl(~)
            [cp1,cp2,cp3] = deal(false);
        end
        %=============================
        function [ft1,ft2,ft3] = isInputFixedSizeImpl(~)
            [ft1,ft2,ft3] = deal(true);
        end
        %=============================
        % ===================================================================
        % SAIDAS DO BLOCO
        % Nomes das variáveis de saída para compor o bloco
        function [n1,n2,n3,n4,n5,n6,n7,n8,n9,n10,n11,n12] = getOutputNamesImpl(~)
            n1  = 'Feasible';      % Dim=1
            n2  = 'Num.Iteracoes'; % Dim=1
            n3  = 'TempoSolver';   % Dim=1
            n4  = 'U';             % Dim=nu, Ação em q1, q2, T1, T2
            n5  = 'DeltaU';        % Dim=nu, DeltaU em q1, q2, T1, T2
            n6  = 'Jy';            % Custo parcial referente as saidas controladas por setpoint (Dim=1)
            n7  = 'Ju';            % Custo parcial referente as ações de controle (Dim=1)
            n8  = 'Jr';            % Custo parcial referente as variações nas ações de controle (Dim=1)
            n9  = 'ErroX';         % Diferença entre as medições atuais e as predições no instante anterior (Dim = nx)
            n10 = 'ErroY';         % Diferença entre as saidas atuais e as saidas preditas no instante anterior (Dim = ny)
            n11 = 'Xk ... Xk+Hp';  % Estados atuais e futuros (Dim = nx*(1+Hp) )
            n12 = 'Uk ... Uk+Hc';  % Ações de controle para aplicar - atual e futuras (Dim = nu*Hc)
        end
        %=============================
        function Dim = getNumOutputsImpl(~)     % Número de pinos na saida do bloco MPC
            Dim = 12;
            %  1 - Feasible (Dim=1)
            %  2 - Iteracoes (Dim=1)
            %  3 - TempoSolver (Dim=1)
            %  4 - Ação de controle (Dim=nu)      % Ação em q1, q2, T1, T2
            %  5 - DeltaU (Dim=nu)                % DeltaU em q1, q2, T1, T2
            %  6 - Jy = Custo parcial referente as saidas controladas por setpoint (Dim=1)
            %  7 - Ju = Custo parcial referente as ações de controle (Dim=1)
            %  8 - Jr = Custo parcial referente as variações nas ações de controle (Dim=1)
            %  9 - ErroX = diferença entre as medições atuais e as predições no instante anterior (Dim = nx)
            % 10 - ErroY = diferença entre as saidas atuais e as saidas preditas no instante anterior (Dim = ny)
            % 11 - X = Estados atuais e futuros (Dim = nx*(1+Hp) )
            % 12 - U = Ações de controle para aplicar - atual e futuras (Dim = nu*Hp)
        end
        %=============================
        function [Feasible, Iteracoes, TempoSolver,...
                  Uout, DeltaU, Jy, Ju, Jr,...
                  ErroX, ErroY, X, U] ...
                  = getOutputSizeImpl(~) % Organização da saida do bloco MPC
            
            % Carrega variáveis apenas para extrair automaticamente a dimensão de saída do bloco MPC
            MPC = evalin('base','MyMPC');  % Variável temporária
            nx  = MPC.Modelo.nx;
            nu  = MPC.Modelo.nu;
            ny  = MPC.Modelo.ny;
            Hp  = MPC.Sintonia.Hp;

            % Define as dimensões de cada porta de saida do bloco MPC
            [Feasible, Iteracoes, TempoSolver, Jy, Ju, Jr] = deal(1);  % Todos tem dimensão 1
            [Uout, DeltaU] = deal(nu); % Todos tem dimensão nu
            ErroX = nx;     % Dimensão nx
            ErroY = ny;     % Dimensão ny
            X = nx*(1+Hp);  % Dimensão do estados atuais e futuros preditos de 1 até Hp (por isso 1+Hp)
            U = nu*Hp;      % Dimensão das ações de controle de 1 ate Hp

            % SaidaMPC = [Feasible, Iteracoes, TempoSolver, Uout, DeltaU, Jy, Ju, Jr, ErroX, ErroY,     X,        U   ];
            % Dim      = [  1     ,     1    ,      1     ,   nu,   nu  ,  1,  1,  1,   nx ,   ny ,  nx*(1+Hp)  nu*Hp ];
        end
        %=============================
        % Tempo de amostragem discreto e explícito. Herdado, ele vira contínuo
        % por causa do Acionamento (TransferFcn) e o ode4 passa a chamar o
        % stepImpl também nos passos menores: o solver roda várias vezes por
        % amostra e a predição guardada fica adiantada em um passo
        function sts = getSampleTimeImpl(obj)
            Ts = evalin('base','MyMPC.Ts');
            sts = createSampleTime(obj,'Type','Discrete','SampleTime',Ts);
        end
        %=============================
        function [dt1,dt2,dt3,dt4,dt5,dt6,dt7,dt8,dt9,dt10,dt11,dt12]...
                  = getOutputDataTypeImpl(~)   % Tipo das variáveis de saída - usamos todas "double"
            [dt1,dt2,dt3,dt4,dt5,dt6,dt7,dt8,dt9,dt10,dt11,dt12] = deal('double'); 
        end
        % %=============================
        function [cp1,cp2,cp3,cp4,cp5,cp6,cp7,cp8,cp9,cp10,cp11,cp12]...
                  = isOutputComplexImpl(~)
            [cp1,cp2,cp3,cp4,cp5,cp6,cp7,cp8,cp9,cp10,cp11,cp12] = deal(false);
        end
        %===============
        function [ft1,ft2,ft3,ft4,ft5,ft6,ft7,ft8,ft9,ft10,ft11,ft12]...
                  = isOutputFixedSizeImpl(~)
            [ft1,ft2,ft3,ft4,ft5,ft6,ft7,ft8,ft9,ft10,ft11,ft12] = deal(true);
        end
        %% ======================================================================
        %%  =========== Outras funções do bloco Casadi
        %         function resetImpl(obj)
        %         end
        %===============
        %% ======================================================================
        % Inicialização geral dos parâmetros e solver - só passa aqui uma única vez
        function setupImpl(obj,~,~,~)
            tInicializa=tic;              % Marcador para o tempo gasto na Inicialização
            import casadi.*               % Importação da biblioteca Casadi (tem de estar no path)

            %% Carrega parâmetros definidos pelo usuário
            MPC = evalin('base','MyMPC'); % Variável temporária - Resgata parâmetros do MPC
            obj.MyMPC = MPC;              % Guarda no cache para uso futuro

            %% Carrega condições inciais conhecidas apenas para inicializar simulação
            XIni = MPC.Inicializa.XIni(:); % Condições iniciais das variáveis (estados X) do processo
            UIni = MPC.Inicializa.UIni(:); % Condições iniciais das entradas (manipuladas U) do processo

            %% Monta função Y=h(x) para solução com variáveis simbólicas
            EstadosMedidos = SX.sym('EstadosMedidos',MPC.Modelo.nx,1);

            % Guarda função y=h(x) pois será requerida na simulação
            obj.fcao_h = Function('Matriz_h',{EstadosMedidos},{MPC.Modelo.Matriz_h*EstadosMedidos});
 
            %% Gera primeira predição para o passo de execução do MPC ter a predição do passo anterior
            x_predito = UpdateModelo(MPC.Ts,XIni(:),UIni(:),MPC.Modelo.ModeloPreditor,MPC.Modelo.MetodoIntegracao);
            obj.Predicao = full(x_predito);  % Guarda primeiro valor predito, apenas para inicialização

            %% Condições inciais para algumas das variáveis de decisão do MPC [ x0 u0 ]
            obj.x0 = repmat(XIni(:),1+MPC.Sintonia.Hp,1); % Condição incial das variáveis medidas (estados X) atuais e futuros
            obj.u0 = repmat(UIni(:),MPC.Sintonia.Hp,1);   % Condição inicial para as ações de controle (U) em todo o horizonte Hp futuro

            % A força do mancal vale Kf*i^2/s^2, então dF/di = 0 exatamente em
            % i = 0. Partindo de corrente nula o solver enxerga gradiente zero e
            % devolve a própria origem. Uma semente pequena nas correntes tira o
            % palpite inicial desse ponto estacionário
            if isfield(MPC.Sintonia,'SementeU')
                semente = MPC.Sintonia.SementeU(:);
                obj.u0 = obj.u0 + repmat(semente,MPC.Sintonia.Hp,1);
            end

            %% Guarda flag que indica condição de Debug
            obj.Debug = MPC.Debug;

            %% =============================================================================================
            %% Até aqui foi a inicialização das variáveis e estruturas, salvando em cache (OBJ) para que possam ser usadas no StepImpl
            %% =============================================================================================
            %% Funcao para criar o solver
            SolverOptions = evalin('base','MySolverOptions'); % Parametros do IPOPT/Solver
            obj.MySolverOptions = SolverOptions;              % Guarda objeto (usar referências na simulação)

            % Cria a estrutura que vai solucionar o OCP na forma de NLP
            [solver, args_solver] = Cria_solver(MPC,SolverOptions,obj.fcao_h);

            % Atualizando cache de objetos que vão guardar o solver e as restrições
            obj.casadi_solver = solver; % Estrutura para resolução do solver propriamente dito
            obj.lbx = args_solver.lbx;  % Lower Bounds para as variáveis de decisão do MPC
            obj.ubx = args_solver.ubx;  % Upper Bounds para as variáveis de decisão do MPC
            obj.lbg = args_solver.lbg;  % Lower Bounds para as restrições [g] que foram criadas
            obj.ubg = args_solver.ubg;  % Upper Bounds para as restrições [g] que foram criadas

            TempoInicializacao = toc(tInicializa);
            disp("Tempo para inicialização do Solver = " + num2str(TempoInicializacao))
        end

        %% ====================================================================
        %% ======================================================================
        % LÓGICA DE EXECUÇÃO A CADA PASSO DA SIMULAÇÃO (Step Implementation)
        function  [Feasible, Iteracoes, TempoSolver,...
                  U0, DeltaU, Jy, Ju, Jr,...
                  ErroX, ErroY, Xk, Uk] = stepImpl(obj,X0,Ysp,Om)
            t = getCurrentTime(obj);   % Resgata instante de simulação - útil para Debug
            % disp(strcat("Simulação MPC em ",num2str(t)," s"));   % Exemplo de uso do tempo
            import casadi.*                       % Importação da biblioteca Casadi (tem de estar no path)

            %% Resgata informações facilitando os cálculos para a implementação da nova ação de controle
            nx = obj.MyMPC.Modelo.nx;  % Extrai o número de variáveis em DadosProcesso
            nu = obj.MyMPC.Modelo.nu;  % Extrai o número de variáveis nas Ações de controle
            
            Hp = obj.MyMPC.Sintonia.Hp;   % Tamanho do horizonte de predição

            % Inicializa custos parciais que podem compor a função objetivo
            [Jy, Ju, Jr] = deal(0);

            % Resgata última ação de controle aplicada
            U0 = obj.u0(1:nu);                     % Última ação de controle aplicada

            % A rotação não é decidida pelo otimizador: vem do acionamento.
            % Com dUmax(1)=0 ela fica presa neste valor em todo o horizonte
            U0(1) = Om;
            obj.u0(1:nu) = U0;

            XPredito = obj.Predicao;  % Predição dos estados feita no instante anterior
            ErroX = X0 - XPredito;    % Erro entre as medições atuais e a predição feita no instante anterior

            Y0 = full(obj.fcao_h(X0));             % Saidas controladas por setpoint
            YPredito = full(obj.fcao_h(XPredito)); % Predição das saidas controladas por setpoint no instante anterior
            ErroY = Y0 - YPredito;                 % Erro entre as medições atuais e a predição feita no instante anterior

            % ===================================================
            % Inicialização para um novo passo do Solver com base nos novos estados (entradas) medidos do processo
            % De uma forma geral, inicializar com valores atuais e toda a predição já feita antes, deve diminuir o tempo de busca do solver
            % Estes valores de x0 e u0 são sempre atualizados, passando ou não pelo solver
            % Desloca a trajetória ótima anterior e a atualiza com a medição atual para o "warm start" do solver
            obj.x0=[X0; obj.x0(1:end-nx)]; % Atualiza condição inicial dos estados com a medição atual e valores passados
            DeltaU = zeros(nu,1); % Reinicia DeltaU=0 independentemente do Solver encontrar solução

            %% ===================== Parâmetros e atuação do solver ========================================

            %% Atualiza parâmetros que precisam ser enviados ao Solver
            args = struct;        % Inicializa variável que vai armazenar a estrutura de argumentos para o solver
            %      [  Medição  Ação   Ysp     ErroY ]
            args.p=[    X0;     U0;   Ysp;    ErroY ];

            %% Condição inicial para passar ao solver (inclui variáveis de decisão)
            % Trata-se de atualização das condições inciais associadas as variáveis de decisão
            % Caso MultipleShooting: As variáveis de decisão são X e U
            args.x0_solver=[obj.x0;  obj.u0];

            %% Resgata estruturas de restrições guardadas pelo objeto
            args.lbx = obj.lbx;    % Lower Bounds para as variáveis de decisão do MPC (X e U)
            args.ubx = obj.ubx;    % Upper Bounds para as variáveis de decisão do MPC (X e U)
            args.lbg = obj.lbg;    % Lower Bounds para as restrições [g] que foram criadas
            args.ubg = obj.ubg;    % Upper Bounds para as restrições [g] que foram criadas
           
            %% ====================  Nova chamada do Solver  =====================
            TempoIni  = tic;       % Inicaliza contagem de tempo para o Solver
            solver    = obj.casadi_solver('x0',args.x0_solver,'lbx',args.lbx,'ubx',...
                                           args.ubx,'lbg',args.lbg,'ubg',args.ubg,'p',args.p);
%           disp(obj.casadi_solver.stats);   % Se quiser mostrar informações do solver (útil em processo de debug)

            Feasible  = obj.casadi_solver.stats.success;     % Extrai a condição de FEASIBLE do solver (1/0)
            Feasible = double(Feasible);                     % Converte de boolean para double
            Iteracoes = obj.casadi_solver.stats.iter_count;  % Extrai número de iterações realizadas neste ciclo do solver
            
            %% ===============  Consome resultados do Solver  ====================
            % Atualiza dados e aplica ação de controle se for Feasible, caso contrário, mantém tudo como está
            if Feasible          % Se uma solução foi encontrada
                % Saida do Solver. Dimensão = [ EstadosAtuais e futuros em todo Hp  +   U até Hp ]
                Indice = [                             nx*(1+Hp)                           nu*Hp ];
                Solucao_MPC = full(solver.x); % Solução ótima encontrada pelo otimizador
                
                % Extrai parametros da solução dada pelo MPC
                Param = ExtraiParametros(Solucao_MPC, Indice,{'Xk','Uk'});  
                Xk = Param.Xk; % Estados atuais + estados preditos de 1 até Hp
                Uk = Param.Uk; % Ações de controle preditas de 1 até Hp
                DeltaU = Uk(1:nu) - U0; % DeltaU = Ação proposta para agora, menos a ação antes aplicada

                % Como o solver indica novo futuro predito, atualiza x0 e u0 para os próximos ciclos
                obj.x0 = Xk;      % Guarda nova condição inicial x0 para os estados atuais e preditos pelo solver
                obj.u0 = Uk;      % Guarda ações de controle (U ótimos) atuais e preditos pelo solver

                [Jy, Ju, Jr ] = CalcCusto(Xk, Uk, obj.MyMPC, ErroY, Ysp,obj.fcao_h);

            end
            TempoSolver = toc(TempoIni);  % Feasible ou não, indica tempo gasto pelo Solver

            %% ====================  Atualizações necessárias   =====================
            %  Independentemente do Solver ter encontrado uma solução ótima
            Xk = obj.x0;      % Resgata valores para disponibilizar na saida do bloco MPC
            Uk = obj.u0;      % Resgata valores para disponibilizar na saida do bloco MPC
            U0 = Uk(1:nu);    % Extrai a primeira ação de controle, independentemente do horizonte

            % Mostra informações para Debug
            if obj.Debug
                SimTime = getCurrentTime(obj);   % Resgata instante de simulação - útil para Debug
                disp("2 - Tempo = "+num2str(SimTime)+"   Step do MPC")
                disp(X0);
                disp(U0);
            end

            % Só exemplo para debug - testa se as variações violaram as restrições
            % for i=1:nx
            %     if abs(DeltaU(i))>obj.MyMPC.Restricoes.dUmax(i)+obj.MySolverOptions.ipopt.bound_relax_factor
            %         disp(strcat("Simulação MPC em ",num2str(t)," s"))   % Só aqui usamos o tempo, útil para debug !!
            %         disp(strcat("Exceto por tolerâncias do Solver, como poderia ter Delta(",num2str(i),")  > ",num2str(obj.MyMPC.dUmax(i))," ??"))
            %     end
            % end

            % Para atualizar o valor predito, a partir da condição atual, é necessário estimar o próximo passo
            Xpredito = UpdateModelo(obj.MyMPC.Ts,X0,U0,obj.MyMPC.Modelo.ModeloPreditor,obj.MyMPC.Modelo.MetodoIntegracao);
            obj.Predicao = full(Xpredito); % Guarda predição para que possamos avaliar o erro de predição no próximo ciclo

        end
    end % Dos METODOS
end     % Da Classe

%% ===============================================================================
%% ==================  FIM DO PROGRAMA PRINCIPAL  ================================
%% ===============================================================================

%% ==============================================================================
%% Função para calcular os custos parciais que direcionaram o Solver
function [Jy, Ju, Jr] = CalcCusto(Xk, Uk, MyMPC, ErroY, Ysp, fcao_h)
    nx = MyMPC.Modelo.nx;  % Extrai o número de variáveis em DadosProcesso
    nu = MyMPC.Modelo.nu;  % Extrai o número de variáveis nas Ações de controle
    
    Hp = MyMPC.Sintonia.Hp;   % Tamanho do horizonte de predição
    Hc = MyMPC.Sintonia.Hc;   % Tamanho do horizonte de controle

    Qy = MyMPC.Sintonia.Qy;   % Matriz que pondera erro em relação as saidas desejadas
    Qu = MyMPC.Sintonia.Qu;   % Matriz que pondera as ações de controle
    R  = MyMPC.Sintonia.R;    % Matriz que pondera a variação nas ações de controle 

    Xmax = MyMPC.Restricoes.Xmax;    % Limite máximo para os estados X
    Ymax = full(fcao_h(Xmax));       % Limite máximo para as saidas Y
    Umax = MyMPC.Restricoes.Umax;    % Limite máximo para as entradas U

    X = reshape(Xk,nx,Hp+1); % Instantes k em colunas e nx variáveis em linhas
    U = reshape(Uk,nu,Hp);   % Instantes k em colunas e nu variáveis em linhas

    [Jy, Jr, Ju] = deal(0);  % Inciializa custos

    for k=1:Hp   % Para todo o horizonte de predição Hp
        % Incrementa custo com a diferença entre as saidas estimadas e o setpoint desejado
        % Observar que o ErroY entra para zerar offset provocado pelo erro do estimador
        y_saida = full(fcao_h(X(:,k+1)));  % Saida estimada (variáveis controladas por setpoint - retorna coluna) 
        y_custo = (y_saida-Ysp+ErroY)./Ymax(:);  % Normaliza
        Jy = Jy + y_custo' * Qy * y_custo;
    end

    for k=1:Hc   % Para todo o horizonte de controle Hc
        % Incrementa custo com a ação de controle U
        u_custo = U(:,k)./Umax(:);  % Normaliza
        Ju = Ju + u_custo' * Qu * u_custo;
    end

    for k=2:Hc   % Para todo o horizonte de controle Hc
        % Incrementa custo com o valor de DeltaU
        Delta = U(:,k) - U(:,k-1);  % Variação nas entradas
        Delta = Delta./Umax(:);     % Normaliza
        Jr = Jr + Delta' * R * Delta;
    end
end
%% ==============================================================================