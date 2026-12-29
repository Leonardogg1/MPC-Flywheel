classdef block_Processo < matlab.System
%% ==========================================================================
% Equações diferenciais para representar a dinâmica de um rotor rígido apoiado
% em dois mancais, com rigidez e amortecimento passivos e mancal ativo não
% linear. As entradas são a velocidade de rotação e as quatro correntes de
% controle. As saidas são os nove estados: as quatro posições nos eixos dos
% mancais, as quatro velocidades e a fase acumulada.
%
% As velocidades e a fase saem do próprio estado integrado, e não de uma
% reconstrução no diagrama. A diferença finita (q[k]-q[k-1])/Ts devolve
% exatamente V[k-1] e entregava ao MPC um estado atrasado em uma amostra

%% ==========================================================================
    % ===================================================================
    % PARÂMETROS DA MÁSCARA QUE PODE SER AUTOMATICAMENTE CRIADA PARA O BLOCO
    properties      % Não usamos no exemplo
        % m = 0;     % Massa do rotor [kg]
        % K = 0;     % Rigidez do mancal [N/m]
    end
        
    % ===================================================================
    % Para funcionar corretamente parecia que o simulink precisava que o estado
    % do objeto ficasse em DiscreteState - NÃO PRECISA !
    properties (DiscreteState)   % Não usamos e não parece ser necessário
    end

    % ===================================================================
    % PROPRIEDADES PRIVADAS (cache de Estado e de variáveis para usar no StepImpl)
    properties (Access = private)
        % --- Estados ---
        X     % Contém as posições, as velocidades e a fase acumulada
        U     % Contém entradas U = [Om, iX1, iX2, iY1, iY2] do processo
    
        % --- Parâmetros de Simulação e Modelo ---
        % Foram definidos na CarregaDados.m
        Ts                % Tempo de amostragem      
        ModeloDinamico    % Modelo dinâmico x' = f(x,u) representativo do processo
        MetodoIntegracao  % Método de Integração
        Debug             % (1/0) Flag para permitir/inibir mensagens de Debug
    end    
%% ==========================================================================
    methods (Access = protected)
        %% ==================================================================
        % MÉTODOS ESTÉTICOS
        % ===================================================================
        % ENTRADAS DO BLOCO
        % Nomes das variáveis de entrada para compor o bloco
        function [n1,n2,n3,n4,n5] = getInputNamesImpl(~)
            n1 = 'Rotação (Om) [rad/s]';
            n2 = 'Corrente mancal 1 plano x (iX1) [A]';
            n3 = 'Corrente mancal 2 plano x (iX2) [A]'; 
            n4 = 'Corrente mancal 1 plano y (iY1) [A]'; 
            n5 = 'Corrente mancal 2 plano y (iY2) [A]'; 
        end
        % ===================================================================
        % SAIDAS DO BLOCO
        % Nomes das variáveis de saída para compor o bloco
        % As quatro primeiras mantêm a ordem antiga, então os Goto dos
        % scopes continuam ligados nas mesmas portas
        function varargout = getOutputNamesImpl(~)
            varargout = {'X1 [m]', 'X2 [m]', 'Y1 [m]', 'Y2 [m]', ...
                         'Vx1 [m/s]', 'Vx2 [m/s]', 'Vy1 [m/s]', 'Vy2 [m/s]', ...
                         'Gamma [rad]'};
        end
        %=============================
        function n = getNumOutputsImpl(~)
            n = 9;   % Um pino por estado, na ordem de DefineModelo
        end
        %=============================
        function varargout = getOutputSizeImpl(~)
            % Quantidade de variáveis que compõe cada saida do bloco
            varargout = repmat({1}, 1, 9);
        end
        %=============================
        function varargout = getOutputDataTypeImpl(~)
            varargout = repmat({'double'}, 1, 9);
        end
        %=============================
        function varargout = isOutputComplexImpl(~)
            varargout = repmat({false}, 1, 9);
        end
        %=============================
        function varargout = isOutputFixedSizeImpl(~)
            varargout = repmat({true}, 1, 9);
        end
        %=============================
        % Tempo de amostragem discreto e explícito, igual ao do MPC. Herdado,
        % ele vira contínuo por causa do Acionamento (TransferFcn)
        function sts = getSampleTimeImpl(obj)
            Ts = evalin('base','P.Ts');
            sts = createSampleTime(obj,'Type','Discrete','SampleTime',Ts);
        end

        % ===================================================================
        % SETUP (Roda apenas 1 vez antes da simulação começar)
        % ===================================================================
        function setupImpl(obj,~,~,~,~,~)  % Rotina de Setup Implementation
            % Resgata do Workspace os parâmetros definidos pelo usuário
            P = evalin("base", 'P');

            % --- Cache de parâmetros gerais ---
            obj.Ts               = P.Ts;
            obj.ModeloDinamico   = P.Modelo.ModeloDinamico;
            obj.MetodoIntegracao = P.MetodoIntegracao;
            obj.Debug            = P.Debug;
            
            % --- Condições iniciais dos estados ---
            obj.X = P.Inicializa.XIni(:);  % Sempre em forma de coluna

            % --- Condições inciais nas entradas do processo ---
            obj.U = [P.Inicializa.UIni(1); P.Inicializa.IIni(:)];  % O que sairá do bloco é o UPDATE e não este valor inicial
        end

        %% ====================================================================
        % LÓGICA DE ATUALIZAÇÃO DOS ESTADOS DA SAIDA DO BLOCO A CADA PASSO DA SIMULAÇÃO
        function updateImpl(obj,Om,iX1,iX2,iY1,iY2)            

            % Resgata estados atuais do processo
            Xm = obj.X;             

            % Resgata entradas atuais no processo
            Uk = [Om; iX1; iX2; iY1; iY2];  

            % Um passo na função que representa o sistema dinâmico
            % Resolve a função simbólica que representa sistema dinâmico X' = f(X,U)
            % Atualiza modelo de acordo com os estados atuais e entradas atuais
            NewX = UpdateModelo( ...
                obj.Ts, ...
                Xm(:), ...
                Uk(:), ...
                obj.ModeloDinamico, ...
                obj.MetodoIntegracao);
          
            % Guarda informações atualizadas da entrada atual e dos novos estados
            obj.X = full(NewX); % Guarda novos estados em formato numérico
            obj.U = Uk;         % Guarda entradas atuais

            % Mostra informações para Debug
            if obj.Debug
                SimTime = getCurrentTime(obj);   % Resgata instante de simulação - útil para Debug
                disp("3 - Tempo = "+num2str(SimTime)+"   Update Outputs do Processo")
                disp(Xm);
                disp(Uk);
            end
        end
        
        %% ====================================================================  
        % LÓGICA PARA INDICAR ESTADOS QUE SAIRÃO DO BLOCO
        function varargout = outputImpl(obj,~,~,~,~,~)

            % Apenas lê o estado para colocar valores na saida do bloco.
            % Ordem: X1 X2 Y1 Y2 · Vx1 Vx2 Vy1 Vy2 · Gamma
            varargout = num2cell(obj.X(1:9).');

            % Mostra informações para Debug
            if obj.Debug
                disp("===========================================")
                SimTime = getCurrentTime(obj);   % Resgata instante de simulação - útil para Debug
                disp("1 - Tempo = "+num2str(SimTime)+"   Define Outputs do Processo")
                disp(obj.X);
                disp(obj.U);
            end
        end

    end % Dos METODOS
end     % Da Classe
%% =================================================================================
%  FUNÇÕES AUXILIARES EXCLUSIVAS
%% =================================================================================