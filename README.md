# MPC para rotor de flywheel sobre mancais magnéticos

Controle preditivo não linear (NMPC) da posição de um rotor rígido apoiado em dois mancais, com rigidez e amortecimento passivos e atuação magnética ativa. A implementação usa MATLAB/Simulink, e o problema de otimização é montado com [CasADi](https://web.casadi.org/) e resolvido pelo IPOPT.

## Modelo

- **Estados (9):** posições `X1 X2 Y1 Y2` nos eixos dos mancais, as quatro velocidades e a fase acumulada `Gamma`.
- **Entradas (5):** rotação `Om` e as correntes `iX1 iX2 iY1 iY2`. O MPC recebe a rotação como medição e a mantém constante no horizonte.
- **Saídas (4):** as posições nos eixos dos mancais, com referência zero (rotor centrado).
- **Efeitos incluídos:** acoplamento giroscópico, desbalanceamento por excentricidade e força magnética não linear, proporcional a `i²/s²`.

O MPC usa *multiple shooting*, com `Hp = 100`, `Hc = 20` e período de amostragem de 1 ms. O preditor é o mesmo modelo da planta, integrado por Runge-Kutta de 4ª ordem.

## Requisitos

- MATLAB e Simulink R2024b
- CasADi 3.8.0 para MATLAB (não incluído neste repositório)

## Como rodar

1. Clone o repositório.
2. Baixe o CasADi na [página oficial](https://web.casadi.org/get/) e extraia o conteúdo em uma pasta `casadi/` na raiz do projeto.
3. No MATLAB, com a raiz do projeto como pasta atual:

   ```matlab
   addpath(pwd, fullfile(pwd, 'casadi'))
   open_system('FessMPC')
   sim('FessMPC')
   ```

O modelo carrega os parâmetros sozinho ao iniciar, chamando `CarregaDadosMPC`. Essa rotina executa `clear` e apaga as variáveis da área de trabalho.

## Arquivos

| Arquivo | Função |
|---|---|
| `FessMPC.slx` | Simulação em malha fechada com o MPC |
| `FessMA.slx` | Modelo da planta em malha aberta, em diagrama de blocos |
| `FessMPC_R2026a.slx` | Versão do `FessMPC` salva no R2026a; não abre no R2024b |
| `CarregaDados.m` | Parâmetros da planta e da simulação |
| `CarregaDadosMPC.m` | Sintonia, restrições e opções do solver |
| `DefineModelo.m` | Equações diferenciais em forma simbólica |
| `Calc_regime.m` | Cálculo da condição de regime |
| `UpdateModelo.m` | Integração de um passo (Euler, Heun ou RK4) |
| `Cria_solver.m` | Montagem do problema de otimização |
| `ExtraiParametros.m` | Separação do vetor de parâmetros do solver |
| `block_MPC.m` | Bloco Simulink do controlador |
| `block_Processo.m` | Bloco Simulink da planta |
| `corrige_Processo_FessMPC.m` | Script de migração, já aplicado ao `FessMPC.slx`; não precisa ser executado |

## Limitações conhecidas

- Os parâmetros da planta são de exemplo e não representam um equipamento real.
- Com o limite de corrente atual (`i_max = 0,02 A`), o MPC não consegue corrigir a órbita de desbalanceamento, que exigiria cerca de 0,35 A.
