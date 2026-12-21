
document.querySelector('#print').onclick=()=>window.print();
const search=document.querySelector('#case-search');
search.addEventListener('input',()=>{let count=0;document.querySelectorAll('#case-table tbody tr').forEach(row=>{row.hidden=!row.textContent.toLowerCase().includes(search.value.toLowerCase());if(!row.hidden)count++;});document.querySelector('#case-count').textContent=count+' of 61 cases shown';});
