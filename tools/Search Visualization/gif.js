// GIF89a with a global palette and 9-bit LZW codes. Clear before the dictionary grows to 10 bits.
class GifWriter {
  constructor(width,height) {
    this.parts=[];this.width=width;this.height=height;
    const palette=[];
    for(const r of [0,51,102,153,204,255])for(const g of [0,51,102,153,204,255])for(const b of [0,51,102,153,204,255])palette.push([r,g,b]);
    for(const hex of ['138346','d54b45','156451','6281be','56877b','102e25','536a5e','abb9ac','a3cba4','f8fbf9','f7f9f5','19392f','e5f1e9','ffffff'])palette.push(hex.match(/../g).map(c=>parseInt(c,16)));
    while(palette.length<256)palette.push([255,255,255]);
    this.palette=palette;this.lookup=new Map();
    this.put([...this.ascii('GIF89a'),...this.word(width),...this.word(height),247,0,0,...palette.flat(),
      33,255,11,...this.ascii('NETSCAPE2.0'),3,1,0,0,0]);
  }
  ascii(s){return Array.from(s,c=>c.charCodeAt(0));}
  word(v){return [v&255,(v>>8)&255];}
  put(bytes){this.parts.push(Uint8Array.from(bytes));}
  color(r,g,b){
    const key=(r<<16)|(g<<8)|b;
    if(this.lookup.has(key))return this.lookup.get(key);
    let best=0,dist=Infinity;
    this.palette.forEach(([pr,pg,pb],i)=>{const d=(r-pr)**2+(g-pg)**2+(b-pb)**2;if(d<dist){best=i;dist=d;}});
    this.lookup.set(key,best);return best;
  }
  frame(rgba,delay){
    this.put([33,249,4,4,...this.word(Math.round(delay)),0,0,44,0,0,0,0,...this.word(this.width),...this.word(this.height),0,8]);
    const compressed=[];let bits=0,n=0;
    function emit(code){bits|=code<<n;n+=9;while(n>=8){compressed.push(bits&255);bits>>>=8;n-=8;}}
    const table=new Map();let next=258,prefix=-1;emit(256);
    for(let i=0;i<rgba.length;i+=4){
      const index=this.color(rgba[i],rgba[i+1],rgba[i+2]);
      if(prefix<0){prefix=index;continue;}
      const pair=(prefix<<8)|index;
      if(table.has(pair)){prefix=table.get(pair);continue;}
      emit(prefix);table.set(pair,next++);prefix=index;
      if(next===510){emit(256);table.clear();next=258;}
    }
    emit(prefix);emit(257);if(n)compressed.push(bits&255);
    const blocks=[];
    for(let i=0;i<compressed.length;i+=255){const block=compressed.slice(i,i+255);blocks.push(block.length,...block);}
    blocks.push(0);this.put(blocks);
  }
  finish(){return new Blob([...this.parts,Uint8Array.of(59)],{type:'image/gif'});}
}
