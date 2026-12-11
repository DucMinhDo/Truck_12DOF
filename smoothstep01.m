function h=smoothstep01(z)
%#codegen
z=min(max(z,0.0),1.0);
h=10.0*z*z*z-15.0*z*z*z*z+6.0*z*z*z*z*z;
end
