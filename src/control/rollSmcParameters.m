function p=rollSmcParameters()
%#codegen
% Tractor-only ARC. Positive model moment increases positive tractor roll.
p.mode=2; % 0 passive, 2 ARC-SMC
p.lambda=3;
p.KR=620000;
p.Ksw=600;
p.width=0.30;
p.Mmax=15000;
p.rateMax=15000;
end
