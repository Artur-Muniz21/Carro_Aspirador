# Carro Aspirador


A atividade foi realizada utilizando a ideia de movimentação baseada nos pontos não explorados pelo nosso robozinho. Fizemos uma lógica para converter a posição do carro para pontos para popular o gráfico e armazenado por meio da classe mapper. Com isso conseguimos separar as partes não exploradas pelo robo e fazer uma função de heuristica para fazer uma tomada de decisão para a direção do carro, fazendo um array com os sensores do carro e colocando "pesos" em cada direção, para que exista uma prioridade de movimentação em relação a frente do carro. 

Nosso projeto além de popular o gráfico para mapear o território, obstáculos e áreas não exploradas, também realiza envio de mensagens mqtt, conectadas ao nosso broker hivemq, que interage com o nosso dashboard via websocket, mandando as informações de área explorada por ciclo, eficiência energetica e consumo energético.
