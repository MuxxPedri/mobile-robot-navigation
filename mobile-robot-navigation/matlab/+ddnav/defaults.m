function c=defaults()
% 离线示例坐标以矩形范围的最小 x、y 为数值原点。实车配置必须另行提供。
c.root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
c.lab=fullfile(c.root,'outputs','preview');
c.logs=fullfile(c.root,'outputs','hardware');
c.enableMotion=false;
c.start=[2.10 .60]; c.goal=[.60 2.10]; c.initialYaw=0;
c.field=[0 0 2.70 2.70]; c.white=c.field; c.corner=[0 0 1.20 1.20];
c.paper=[1.55 .60; 2.55 .95; 1.55 .95; 1.80 1.85; .75 1.55; .90 2.55; .40 1.65];
c.paperSize=[.297 .210]; c.forkPaper=4;
c.radius=.18;
c.planPad=.11; c.smoothPad=.09; c.stopPad=.05;  % 车身半径之外的余量 (m)
c.grid=.05; c.lambda=.002; c.dt=.02; c.spacing=.025;
c.period=.10; c.cruise=.10; c.accel=.12; c.maxV=.12; c.maxW=.80;
c.l=.04; c.k=2; c.feedforward=true;
c.tol=.05; c.timeout=100; c.maxError=.18;
end
