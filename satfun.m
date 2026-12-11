function y=satfun(z)
%#codegen
if z>1.0
    y=1.0;
elseif z<-1.0
    y=-1.0;
else
    y=z;
end
end