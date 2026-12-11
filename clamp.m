function y=clamp(x,lo,hi)
%#codegen
if x>hi
    y=hi;
elseif x<lo
    y=lo;
else
    y=x;
end
end
