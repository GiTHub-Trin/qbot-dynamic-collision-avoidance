
clc;
clear;
close all;

dt = 0.1;
maxTime = 120;
mapSize = 6;

botRadius = 0.17;
safeDistance = 0.65;

sensorRange = 2.5;
sensorFOV = deg2rad(220);

speed1 = 1.0;
speed2 = 1.5;

bot3Speed = 0.45;
maxTurnRate = 1.8;

start = [0.5; 0.5];
goal = [5.5; 5.5];

bot1 = [1.5; 3.0; 0];
bot2 = [4.0; 2.0; pi];

bot3 = [start; atan2(goal(2)-start(2), ...
                     goal(1)-start(1))];

heading1 = bot1(3);
heading2 = bot2(3);

figure('Name','LOS Robot Collision Avoidance');
axis equal;
axis([0 mapSize 0 mapSize]);
grid on;
hold on;

for t = 0:dt:maxTime

    if norm(bot3(1:2)-goal) < 0.25
        disp('Bot 3 reached the goal!');
        break;
    end

    heading1 = heading1 + 0.8*randn*sqrt(dt);
    heading1 = reflectHeading(bot1(1:2), heading1, mapSize);

    bot1(1:2) = bot1(1:2) + ...
        speed1*dt*[cos(heading1); sin(heading1)];

    bot1(3) = heading1;


    heading2 = heading2 + 0.8*randn*sqrt(dt);
    heading2 = reflectHeading(bot2(1:2), heading2, mapSize);

    bot2(1:2) = bot2(1:2) + ...
        speed2*dt*[cos(heading2); sin(heading2)];

    bot2(3) = heading2;

    bot1(1:2) = min(max(bot1(1:2), botRadius), ...
                    mapSize-botRadius);
    bot2(1:2) = min(max(bot2(1:2), botRadius), ...
                    mapSize-botRadius);


    obstacles = [bot1(1:2), bot2(1:2)];

    detected = false(1,2);

    for k = 1:2
        rel = obstacles(:,k)-bot3(1:2);
        d = norm(rel);

        if d <= sensorRange && d > 1e-6
            angleToObstacle = atan2(rel(2),rel(1));
            angleError = atan2( ...
                sin(angleToObstacle-bot3(3)), ...
                cos(angleToObstacle-bot3(3)));

            inFOV = abs(angleError) <= sensorFOV/2;

            other = 3-k;
            blocked = segmentBlocked( ...
                bot3(1:2), obstacles(:,k), ...
                obstacles(:,other), 2*botRadius);

            detected(k) = inFOV && ~blocked;
        end
    end

    visibleObstacles = obstacles(:,detected);

    targetDirection = atan2( ...
        goal(2)-bot3(2), goal(1)-bot3(1));

    candidateHeadings = bot3(3) + linspace(-pi,pi,73);
    bestScore = -inf;
    bestHeading = targetDirection;

    for j = 1:numel(candidateHeadings)
        h = candidateHeadings(j);

        goalError = atan2(sin(targetDirection-h), ...
                          cos(targetDirection-h));

        score = 2*cos(goalError);

        lookAhead = 1.0;
        predictedPosition = bot3(1:2) + ...
            lookAhead*[cos(h);sin(h)];

        for k = 1:size(visibleObstacles,2)
            obs = visibleObstacles(:,k);

            pathVector = predictedPosition-bot3(1:2);
            denom = dot(pathVector,pathVector);

            if denom > 1e-9
                u = dot(obs-bot3(1:2),pathVector)/denom;
                u = min(max(u,0),1);
                closestPoint = bot3(1:2)+u*pathVector;
            else
                closestPoint = bot3(1:2);
            end

            clearance = norm(obs-closestPoint) ...
                        - 2*botRadius;

            if clearance < safeDistance
                score = score - 8*(safeDistance-clearance)^2 ...
                              - 3*(safeDistance-clearance);
            end
        end

        turnError = atan2(sin(h-bot3(3)), ...
                          cos(h-bot3(3)));

        score = score - 0.15*abs(turnError);

        if score > bestScore
            bestScore = score;
            bestHeading = h;
        end
    end


    headingError = atan2( ...
        sin(bestHeading-bot3(3)), ...
        cos(bestHeading-bot3(3)));

    turn = max(-maxTurnRate*dt, ...
           min(maxTurnRate*dt,headingError));

    bot3(3) = bot3(3)+turn;

    desiredSpeed = bot3Speed;

    for k = 1:size(visibleObstacles,2)
        rel = visibleObstacles(:,k)-bot3(1:2);
        d = norm(rel);

        if d < 1.0
            desiredSpeed = min(desiredSpeed, ...
                bot3Speed*max(0.15,d/1.0));
        end
    end

    bot3(1:2) = bot3(1:2) + desiredSpeed*dt* ...
        [cos(bot3(3));sin(bot3(3))];



    clf;
    hold on;
    axis equal;
    axis([0 mapSize 0 mapSize]);
    grid on;


    plot(start(1),start(2),'kx','MarkerSize',10, ...
         'LineWidth',2);
    plot(goal(1),goal(2),'gp','MarkerSize',14, ...
         'MarkerFaceColor','g');


    drawBot(bot1,botRadius,'r');
    drawBot(bot2,botRadius,[0.9 0.4 0]);

    drawBot(bot3,botRadius,'b');

    angles = linspace(bot3(3)-sensorFOV/2, ...
                      bot3(3)+sensorFOV/2,60);

    plot(bot3(1)+sensorRange*cos(angles), ...
         bot3(2)+sensorRange*sin(angles), ...
         'b:');


    for k = 1:2
        if detected(k)
            plot([bot3(1),obstacles(1,k)], ...
                 [bot3(2),obstacles(2,k)], ...
                 'm--','LineWidth',1.5);
        end
    end

    plot([bot3(1),goal(1)], ...
         [bot3(2),goal(2)],'g:');

    title(sprintf('LOS Avoidance | Time = %.1f s',t));
    xlabel('X position (m)');
    ylabel('Y position (m)');

    legend('Start','Goal','Bot 1','Bot 2','Bot 3', ...
           'LOS field of view','Detected obstacle', ...
           'Location','northoutside');

    drawnow;
end

if norm(bot3(1:2)-goal) >= 0.25
    disp('Simulation time limit reached.');
end


function h = reflectHeading(pos,h,mapSize)
    margin = 0.4;


    if pos(1) < margin
        h = 0;
    elseif pos(1) > mapSize-margin
        h = pi;
    elseif pos(2) < margin
        h = pi/2;
    elseif pos(2) > mapSize-margin
        h = -pi/2;
    end
end

function blocked = segmentBlocked(a,b,center,radius)

    v = b-a;
    denom = dot(v,v);

    if denom < 1e-12
        blocked = false;
        return;
    end

    u = dot(center-a,v)/denom;
    u = min(max(u,0),1);

    closest = a+u*v;
    blocked = norm(center-closest) < radius;
end

function drawBot(bot,radius,color)
    th = linspace(0,2*pi,40);

    plot(bot(1)+radius*cos(th), ...
         bot(2)+radius*sin(th), ...
         'Color',color,'LineWidth',2);

    quiver(bot(1),bot(2), ...
           radius*cos(bot(3)), ...
           radius*sin(bot(3)),0, ...
           'Color',color,'LineWidth',1.5, ...
           'MaxHeadSize',2);
end
